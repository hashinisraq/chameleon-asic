"""The v1 protocol test suite, run on the Chameleon golden model.

Ported from tt-protocol-emulator (model/test_model.py). The v1 programs run as they are
(one Modbus line added for the 32-bit CRC), through the v1 word format of the host side
(class Chip below). Changes against v1, each marked where it is made:
  * 16-bit FIFO words sit in the upper half of a 32-bit word for top-end shifts;
  * IMEM is written only while the engine is disabled;
  * tests with taken conditional jumps at divider 1 run at divider 2 (periods doubled):
    on Chameleon such a jump costs one more clock at divider 1 (see docs/spec.md 4).

Run:  python3 model/test_protocols.py     (or: cd model && python3 -m pytest -q test_protocols.py)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from asm import assemble                    # noqa: E402
from sim import Chip as Chip32, WR_TXF, RD_RXF, RD_DBG, RD_STATUS, CFG_FIELDS  # noqa: E402


def _field(chip, eng, name):
    r, lsb, w = CFG_FIELDS[name]
    return (chip.eng[eng].regs[r] >> lsb) & ((1 << w) - 1)


class Chip(Chip32):
    """v1 word format on Chameleon (what the host driver's v1 mode does): a v1 16-bit FIFO
    word is the upper half of a 32-bit word where bits are shifted at the top end, i.e.
    TX words of a program that uses OUT with OUT_SHR = 0, and RX words of a program that
    uses IN with IN_SHR = 1. RX words are cut to 16 bits."""

    def __init__(self, n_engines=3):
        super().__init__(n_engines)
        self.uses = [(False, False)] * n_engines

    def load(self, eng, prog, **fields):
        ops = {w >> 29 for w in prog.words}
        self.uses[eng] = (3 in ops, 2 in ops)              # (OUT, IN)
        super().load(eng, prog, **fields)

    def host(self, cmd, eng=0, addr=0, data=0):
        if cmd == WR_TXF and self.uses[eng][0] and not _field(self, eng, "out_shr"):
            data = (data & 0xFFFF) << 16
        v = super().host(cmd, eng, addr, data)
        if cmd == RD_RXF:
            if self.uses[eng][1] and _field(self, eng, "in_shr"):
                v >>= 16
            v &= 0xFFFF                                    # a v1 host sees 16-bit words
        return v
from protocols import (uart_wave, i2c_word, i2c_wired_and, I2CTarget,  # noqa: E402
                       spi_word, SPITarget, JTAGTap, jtag_words, jtag_read_idcode_seq,
                       ws2812_decode)
from protocols import (shift_segments, shift_read_bits, swd_line_reset, swd_read,  # noqa: E402
                       swd_write, swd_parse_read, SWDTarget, mdio_read, mdio_write, MDIOPhy,
                       bidir_line, ps2_wave, crc8_maxim, onewire_word, OneWireDevice,
                       spi_controller_wave, nec_words, IRReceiver, nec_decode,
                       manchester_frame, manchester_find, manchester_decode_wave,
                       uart_wave_parity, uart_decode_parity)
from protocols import (crc8_smbus, i2c_pec_word, i2c_controller_gen, I2CTargetHost,  # noqa: E402
                       usb_crc16, usb_packet, usb_ls_decode, can_tx_words, can_decode,
                       CANNode)


def run_chip(chip, cycles, device, tx, rx_engines=(0, 1)):
    """Generic harness. device(outputs) -> (ui_in, uio_in) for this cycle.
    tx: list of (engine, word) streamed in order. Returns ({engine: [rx words]}, [uo samples])."""
    pending, rx, samples = list(tx), {e: [] for e in rx_engines}, []
    for _ in range(cycles):
        ui_in, uio_in = device(chip.outputs())
        if pending and len(chip.eng[pending[0][0]].txf) < 4:
            e, w = pending.pop(0)
            chip.host(WR_TXF, e, 0, w)
        uo, _, _ = chip.step(ui_in, uio_in)
        samples.append(uo)
        for e in rx_engines:
            while chip.eng[e].rxf:
                rx[e].append(chip.host(RD_RXF, e))
    return rx, samples


SHIFT_CFG = dict(clkdiv_int=2, side_base=6, out_base=13, out_count=1, in_base=13, set_base=13,
                 set_count=1, out_shr=1, in_shr=1, autopull=1, pull_thresh=16)

PROG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "programs")


def prog(name):
    with open(os.path.join(PROG_DIR, name)) as fh:
        return assemble(fh.read())


# ---------------- reference decoders (independent of the model) ----------------
def uart_decode(samples, period):
    out, i, n = [], 0, len(samples)
    while i < n and samples[i] == 0:          # wait for idle high
        i += 1
    while True:
        while i < n and samples[i] == 1:
            i += 1
        if i >= n:
            break
        mid = i + period // 2
        if mid + period * 9 >= n:
            break
        assert samples[mid] == 0, "glitch: start bit not low at mid-bit"
        b = 0
        for k in range(8):
            b |= samples[mid + period * (k + 1)] << k
        assert samples[mid + period * 9] == 1, "framing error: stop bit low"
        out.append(b)
        i = mid + period * 9
    return out


# ---------------- assembler ----------------
def test_uart_tx():
    chip = Chip()
    TX = 5                                     # engine pin 5 = uo[0]
    DIV = 4                                    # tick every 4 clocks -> 32 clocks per bit
    chip.load(0, prog("uart_tx.asm"), clkdiv_int=DIV, out_base=TX, out_count=1,
              side_base=TX, out_shr=1)
    chip.enable(0b0001, restart=0b0001)
    data = [0x55, 0xA3, 0x00, 0xFF, 0x0F]
    pending, samples = list(data), []
    for _ in range(2500):
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        uo, _, _ = chip.step()
        samples.append(uo & 1)
    assert uart_decode(samples, DIV * 8) == data


def test_spi_mode0_loopback():
    chip = Chip()
    SCK, MOSI, MISO = 6, 7, 0                  # uo[1], uo[2], ui[3]
    chip.load(0, prog("spi_mode0.asm"), clkdiv_int=4, side_base=SCK, out_base=MOSI,
              out_count=1, in_base=MISO, autopull=1, autopush=1, pull_thresh=8,
              push_thresh=8, out_shr=0, in_shr=0)
    chip.enable(0b0001, restart=0b0001)
    data = [0xA5, 0x3C, 0xFF, 0x01, 0x80]
    pending, rx, uo, rising, last_sck = list(data), [], 0, 0, 0
    for _ in range(1500):
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0) << 8)
        miso = (uo >> 2) & 1                   # loopback MOSI -> MISO
        uo, _, _ = chip.step(ui_in=miso << 3)
        sck = (uo >> 1) & 1
        rising += sck and not last_sck
        last_sck = sck
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0) & 0xFF)
    assert rx == data
    assert rising == 8 * len(data)
    assert (uo >> 1) & 1 == 0                  # SCK idles low (mode 0)


def test_crc8_smbus():
    chip = Chip()
    chip.load(0, prog("crc_stream.asm"), out_shr=0, crc_poly=0x07, crc_init=0x00,
              crc_width=8, crc_snoop_in=0)
    chip.enable(0b0001, restart=0b0001)
    pending = list(b"123456789")
    for _ in range(200):
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0) << 8)
        chip.step()
    assert not pending
    assert chip.host(RD_DBG, 0, 5) == 0xF4     # CRC-8/SMBUS check value


def test_flags_between_engines():
    chip = Chip()
    chip.load(1, assemble("wait 1 flag 3\nset x, 21\nidle: jmp idle"))
    chip.load(0, assemble("set y, 0\nwait 1 gpio 31 [3]\nflag set 3\nidle: jmp idle"))
    # engine 0 must not reach 'flag set' yet: gpio 31 -> pin 11 (uo[6]) is low
    chip.enable(0b0011, restart=0b0011)
    for _ in range(20):
        chip.step()
    assert chip.host(RD_DBG, 1, 1) == 0        # engine 1 still waiting
    chip.enable(0b0010)                        # Chameleon: IMEM writes need the engine off
    chip.load(0, assemble("flag set 3\nidle: jmp idle"))
    chip.enable(0b0011, restart=0b0001)
    for _ in range(10):
        chip.step()
    assert chip.host(RD_DBG, 1, 1) == 21       # engine 1 released
    assert chip.host(RD_DBG, 0, 6) & 0x08 == 0  # WAIT 1 auto-cleared the flag


def test_clock_divider_fractional():
    chip = Chip()
    chip.load(0, assemble("loop: jmp x--, loop"), clkdiv_int=2, clkdiv_frac=128)  # 2.5
    chip.enable(0b0001, restart=0b0001)
    for _ in range(1000):
        chip.step()
    assert (0 - chip.host(RD_DBG, 0, 1)) & 0xFFFF == 400   # 1000 / 2.5 ticks


def test_uart_rx():
    chip = Chip()
    DIV = 4
    chip.load(0, prog("uart_rx.asm"), clkdiv_int=DIV, in_base=0, jmp_pin=0, in_shr=1)
    chip.enable(0b0001, restart=0b0001)
    data = [0x55, 0xA3, 0x00, 0xFF, 0x81]
    rx = []
    for lvl in uart_wave(data, DIV * 8):
        chip.step(ui_in=lvl << 3)                  # RX = engine pin 0 = ui[3]
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0) & 0xFF)
    assert rx == data, rx
    assert chip.host(RD_STATUS) & 0x100 == 0       # no framing error


def test_uart_rx_framing_error():
    chip = Chip()
    DIV = 4
    chip.load(0, prog("uart_rx.asm"), clkdiv_int=DIV, in_base=0, jmp_pin=0, in_shr=1)
    chip.enable(0b0001, restart=0b0001)
    rx = []
    for lvl in uart_wave([0x11, 0x22, 0x33], DIV * 8, gap=DIV * 8 * 3, bad_stop={1}):
        chip.step(ui_in=lvl << 3)
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0) & 0xFF)
    assert rx == [0x11, 0x33], rx                  # bad frame dropped, next one recovered
    assert chip.host(RD_STATUS) & 0x100            # IRQ flags the framing error


I2C_CFG = dict(clkdiv_int=2, set_base=12, set_count=2, out_base=12, out_count=1,
               in_base=12, side_base=13, out_shr=0, in_shr=0)


def i2c_run(chip, tgt, words, max_cycles=20000):
    """Run the I2C controller on engine 0 against tgt; returns RX words."""
    pending, rx, settle = list(words), [], None
    for _ in range(max_cycles):
        _, uio_out, uio_oe = chip.outputs()
        sda, scl, uio_in = i2c_wired_and(uio_out, uio_oe, tgt)
        tgt.step(sda, scl)
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        chip.step(uio_in=uio_in)
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0) & 0x1FF)
        if settle is None and not pending and len(rx) == len(words):
            settle = 300                           # let STOP finish on the bus
        if settle is not None:
            settle -= 1
            if settle == 0:
                break
    return rx


def test_i2c_write_then_read():
    for stretch in (0, 25):
        chip = Chip()
        chip.load(0, prog("i2c_controller.asm"), **I2C_CFG)
        chip.enable(0b0001, restart=0b0001)
        tgt = I2CTarget(addr=0x50, stretch=stretch)
        A = 0x50 << 1
        # write 0xAB, 0xCD to registers 0x10, 0x11
        rx = i2c_run(chip, tgt, [i2c_word(A, start=True), i2c_word(0x10), i2c_word(0xAB),
                                 i2c_word(0xCD, stop=True)])
        assert [w & 1 for w in rx] == [0, 0, 0, 0], f"missing ACK: {rx}"
        assert tgt.mem[0x10:0x12] == bytes([0xAB, 0xCD])
        # set pointer, repeated START, read two bytes (ACK then NACK + STOP)
        rx = i2c_run(chip, tgt, [i2c_word(A, start=True), i2c_word(0x10),
                                 i2c_word(A | 1, start=True), i2c_word(0xFF, ack_bit=0),
                                 i2c_word(0xFF, ack_bit=1, stop=True)])
        assert [w & 1 for w in rx[:3]] == [0, 0, 0]
        assert [(w >> 1) & 0xFF for w in rx[3:]] == [0xAB, 0xCD], [hex(w) for w in rx]
        assert tgt.log.count(("start", None)) == 3 and tgt.log.count(("stop", None)) == 2


def test_i2c_wrong_address_nack():
    chip = Chip()
    chip.load(0, prog("i2c_controller.asm"), **I2C_CFG)
    chip.enable(0b0001, restart=0b0001)
    tgt = I2CTarget(addr=0x50)
    rx = i2c_run(chip, tgt, [i2c_word(0x42 << 1, start=True, stop=True)])
    assert rx[0] & 1 == 1                          # NACK: nobody pulled SDA in the 9th bit


SPI_CFG = dict(clkdiv_int=4, side_base=6, out_base=7, out_count=1, in_base=0,
               set_base=8, set_count=1, out_shr=0, in_shr=0)


def test_spi_modes_with_cs():
    for mode in range(4):
        chip = Chip()
        chip.load(0, prog(f"spi_mode{mode}_cs.asm"), **SPI_CFG)
        chip.enable(0b0001, restart=0b0001)
        replies = [0xAA, 0xC2, 0x28, 0x55, 0x66]
        tgt = SPITarget(mode, replies)
        words = [spi_word(0x9F), spi_word(0x00), spi_word(0x00, last=True),
                 spi_word(0x03), spi_word(0x10, last=True)]
        pending, rx = list(words), []
        for _ in range(3000):
            uo, _, _ = chip.outputs()
            tgt.step((uo >> 3) & 1, (uo >> 1) & 1, (uo >> 2) & 1)   # CS, SCK, MOSI
            if pending and len(chip.eng[0].txf) < 4:
                chip.host(WR_TXF, 0, 0, pending.pop(0))
            chip.step(ui_in=tgt.miso << 3)
            while chip.eng[0].rxf:
                rx.append(chip.host(RD_RXF, 0) & 0xFF)
        sck_idle = (chip.outputs()[0] >> 1) & 1
        assert sck_idle == mode >> 1, f"mode {mode}: SCK idles at {sck_idle}"
        assert (chip.outputs()[0] >> 3) & 1 == 1, f"mode {mode}: CS not released"
        txs = [t for t in tgt.transactions if t]
        assert txs == [[0x9F, 0x00, 0x00], [0x03, 0x10]], f"mode {mode}: target got {txs}"
        assert rx == [0xAA, 0xC2, 0x28, 0x55, 0x66], f"mode {mode}: rx {[hex(v) for v in rx]}"


JTAG_CFG = dict(clkdiv_int=2, side_base=6, out_base=7, out_count=2, in_base=0,
                out_shr=1, in_shr=1, autopull=1, autopush=1, pull_thresh=16, push_thresh=16)


def test_jtag_idcode():
    chip = Chip()
    chip.load(0, prog("jtag.asm"), **JTAG_CFG)
    chip.enable(0b0001, restart=0b0001)
    tap = JTAGTap(idcode=0x1BA01477)
    seq, first = jtag_read_idcode_seq()
    words, nclk = jtag_words(seq)
    pending, rx = list(words), []
    for _ in range(nclk * 10 + 200):
        uo, _, _ = chip.outputs()
        tap.step((uo >> 1) & 1, (uo >> 3) & 1, (uo >> 2) & 1)        # TCK, TMS, TDI
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        chip.step(ui_in=tap.tdo << 3)
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0))
    tdo = [(w >> k) & 1 for w in rx for k in range(16)]
    idcode = sum(b << k for k, b in enumerate(tdo[first:first + 32]))
    assert idcode == 0x1BA01477, f"IDCODE {idcode:#010x}"
    assert tap.state == "RTI"


def test_ws2812():
    chip = Chip()
    chip.load(0, prog("ws2812.asm"), clkdiv_int=7, clkdiv_frac=128, side_base=6,
              out_shr=0, autopull=1, pull_thresh=8)               # 60 MHz / 7.5 = 8 MHz ticks
    chip.enable(0b0001, restart=0b0001)
    grb = [0xFF, 0x00, 0x80, 0x01, 0x7E, 0xA5]                     # two LEDs
    pending, samples = list(grb), []
    for _ in range(len(grb) * 8 * 75 + 400):
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0) << 8)
        uo, _, _ = chip.step()
        samples.append((uo >> 1) & 1)
    assert ws2812_decode(samples, 7.5) == grb
    assert samples[-300:] == [0] * 300                             # line low = latch


def swd_run(chip, tgt, segs, cycles):
    words, reads = shift_segments(segs)

    def dev(outs):
        uo, uio_out, uio_oe = outs
        line = bidir_line(uio_out, uio_oe, 1, tgt.drive)
        tgt.step((uo >> 1) & 1, line)
        return 0, line << 1
    rx, _ = run_chip(chip, cycles, dev, [(0, w) for w in words], rx_engines=(0,))
    return shift_read_bits(rx[0], reads)


def test_swd():
    chip = Chip()
    chip.load(0, prog("bidir_shift.asm"), **SHIFT_CFG)
    chip.enable(0b0001, restart=0b0001)
    tgt = SWDTarget(dpidr=0x2BA01477)
    segs = (swd_line_reset() + swd_read(0, 0) + [("w", [0, 0])] + swd_write(0, 1, 0x50000000)
            + swd_read(0, 1) + swd_write(1, 1, 0x20000000) + swd_read(1, 1))
    bits = swd_run(chip, tgt, segs, 9000)
    ack, dpidr, par = swd_parse_read(bits[0:38])
    assert (ack, dpidr, par) == (1, 0x2BA01477, True), (ack, hex(dpidr), par)
    assert bits[39:42] == [1, 0, 0]                      # write CTRL/STAT: ACK OK
    ack, ctrl, par = swd_parse_read(bits[43:81])
    assert ctrl == 0xF0000000 and par, hex(ctrl)          # power-up requests acknowledged
    ack, tar, par = swd_parse_read(bits[86:124])
    assert tar == 0x20000000 and par
    assert len(bits) == 124


def test_mdio():
    chip = Chip()
    chip.load(0, prog("bidir_shift.asm"), **SHIFT_CFG)
    chip.enable(0b0001, restart=0b0001)
    phy = MDIOPhy(phyad=1, regs={2: 0x0022, 3: 0x1622, 0: 0x3100})
    segs = mdio_read(1, 2) + mdio_read(1, 3) + mdio_write(1, 0, 0x1140) + mdio_read(1, 0)
    bits = swd_run(chip, phy, segs, 9000)
    vals = []
    for i in range(3):
        b = bits[18 * i:18 * i + 18]
        assert b[1] == 0, "PHY must drive the second turnaround bit low"
        vals.append(sum(x << (15 - k) for k, x in enumerate(b[2:])))
    assert vals == [0x0022, 0x1622, 0x1140], [hex(v) for v in vals]


def test_ps2_rx():
    chip = Chip()
    chip.load(0, prog("ps2_rx.asm"), in_base=0, in_shr=1, crc_width=1, crc_poly=1,
              crc_snoop_in=1)
    chip.enable(0b0001, restart=0b0001)
    keys = [0x1C, 0xF0, 0x1C, 0x5A, 0x00, 0xFF]            # 'A' make/break, Enter, edge values
    wave = ps2_wave(keys, half=24, bad_parity={3})
    it = iter(wave)

    def dev(outs):
        clk, data = next(it, (1, 1))
        return (data << 3) | (clk << 4), 0
    rx, _ = run_chip(chip, len(wave) + 50, dev, [], rx_engines=(0,))
    frames = [w & 0x7FF for w in rx[0]]
    assert [(f >> 1) & 0xFF for f in frames] == keys
    assert all(f & 1 == 0 and f >> 10 == 1 for f in frames)
    assert chip.host(RD_STATUS) & 0x100                  # the bad-parity frame raised IRQ


def test_onewire_read_rom():
    chip = Chip()
    chip.load(0, prog("onewire.asm"), clkdiv_int=6, set_base=12, set_count=1, out_base=12,
              out_count=1, in_base=12, out_shr=1, in_shr=1, crc_poly=0x31, crc_width=8,
              crc_snoop_in=1)
    chip.enable(0b0001, restart=0b0001)
    rom7 = [0x28, 0xA2, 0xD9, 0x84, 0x00, 0x16, 0x02]
    dev = OneWireDevice(rom7, clocks_per_us=3)

    def bus(outs):
        _, uio_out, uio_oe = outs
        master_low = bool(uio_oe & 1) and not (uio_out & 1)
        dev.step(master_low)
        return 0, 0 if (master_low or dev.pull) else 1
    tx = [(0, onewire_word(0)), (0, onewire_word(1, 0x33))] + [(0, onewire_word(2))] * 8
    rx, _ = run_chip(chip, 24000, bus, tx, rx_engines=(0,))
    assert rx[0][0] & 1 == 0, "no presence pulse"
    rom = [w >> 8 for w in rx[0][1:]]
    assert rom == rom7 + [crc8_maxim(rom7)], [hex(b) for b in rom]
    assert chip.host(RD_DBG, 0, 5) == 0                  # CRC unit: ROM incl. CRC byte -> 0


def test_spi_target():
    chip = Chip()
    chip.load(0, prog("spi_target.asm"), in_base=0, jmp_pin=2, out_base=5, out_count=1)
    chip.enable(0b0001, restart=0b0001)
    wave, rises = spi_controller_wave([[0x9F, 0x00, 0x00], [0x03, 0x10]], half=8)
    rises, miso, it = set(rises), [], iter(enumerate(wave))

    def ctrl(outs):
        i, (mosi, sck, cs) = next(it, (None, (0, 0, 1)))
        if i in rises:
            miso.append(outs[0] & 1)
        return (mosi << 3) | (sck << 4) | (cs << 5), 0
    replies = [0xAA, 0xC2, 0x28, 0x55, 0x66]
    rx, _ = run_chip(chip, len(wave) + 50, ctrl, [(0, r << 8) for r in replies],
                     rx_engines=(0,))
    got = [sum(miso[8 * j + k] << (7 - k) for k in range(8)) for j in range(5)]
    assert [w & 0xFF for w in rx[0]] == [0x9F, 0x00, 0x00, 0x03, 0x10]
    assert got == replies, [hex(v) for v in got]


def test_nec_ir_loopback():
    """Engine 0 transmits NEC with a 38 kHz carrier; an IR receiver model demodulates it;
    engine 1 captures pulse lengths; the host decodes the frame."""
    chip = Chip()
    chip.load(0, prog("ir_tx.asm"), clkdiv_int=2, set_base=5, set_count=1, out_shr=1)
    chip.load(1, prog("pulse_capture.asm"), clkdiv_int=4, in_base=0, jmp_pin=0)
    chip.enable(0b0011, restart=0b0011)
    irr = IRReceiver(window=40)

    def dev(outs):
        return irr.step(outs[0] & 1) << 3, 0
    rx, _ = run_chip(chip, 50000, dev, [(0, w) for w in nec_words(0x04, 0x08)], rx_engines=(1,))
    assert nec_decode(rx[1]) == (0x04, 0x08)


def test_manchester_loopback():
    chip = Chip()
    # divider 2: the TX loop has taken conditional jumps with delay 0, which cost one more
    # clock on Chameleon at divider 1
    chip.load(0, prog("manchester_tx.asm"), clkdiv_int=2, side_base=5, autopull=1,
              pull_thresh=8, out_shr=1)
    chip.load(1, prog("manchester_rx.asm"), clkdiv_int=2, in_base=0, jmp_pin=0, in_shr=1,
              autopush=1, push_thresh=16)
    chip.enable(0b0011, restart=0b0011)
    payload = list(b"Manchester!")
    state = {"line": 0}

    def loop(outs):
        lvl = state["line"]
        state["line"] = outs[0] & 1
        return lvl << 3, 0
    rx, samples = run_chip(chip, 7000, loop, [(0, b) for b in manchester_frame(payload)],
                           rx_engines=(1,))
    rx_bits = [(w >> k) & 1 for w in rx[1] for k in range(16)]
    assert manchester_find(rx_bits, nbytes=len(payload)) == payload
    tx_bits = manchester_decode_wave([u & 1 for u in samples], half=16)
    assert manchester_find(tx_bits, nbytes=len(payload)) == payload


UART_P = dict(crc_width=1, crc_poly=1)


def test_uart_parity_tx_rx():
    for odd in (0, 1):
        chip = Chip()
        chip.load(0, prog("uart_tx_parity.asm"), clkdiv_int=4, out_base=5, out_count=1,
                  side_base=5, out_shr=1, crc_init=odd, **UART_P)
        chip.load(1, prog("uart_rx_parity.asm"), clkdiv_int=4, in_base=0, jmp_pin=0,
                  in_shr=1, crc_init=odd, crc_snoop_in=1, **UART_P)
        chip.enable(0b0011, restart=0b0011)
        data = [0x00, 0x01, 0x7F, 0xA5, 0xFF]
        wave = iter(uart_wave_parity([0x3C, 0x81, 0x55], 32, odd=bool(odd), bad_parity={1}))

        def dev(outs):
            return next(wave, 1) << 3, 0
        rx, samples = run_chip(chip, 3000, dev, [(0, b) for b in data], rx_engines=(1,))
        frames = uart_decode_parity([u & 1 for u in samples], 32)
        assert [b for b, _ in frames] == data
        assert all(p == (bin(b).count("1") + odd) & 1 for b, p in frames), frames
        assert [w & 0xFF for w in rx[1]] == [0x3C, 0x81, 0x55]
        assert chip.host(RD_STATUS) & 0x200, "parity error must raise engine 1 IRQ"


def test_uart_rs485_direction():
    chip = Chip()
    chip.load(0, prog("uart_tx_rs485.asm"), clkdiv_int=4, out_base=5, out_count=1, side_base=5,
              out_shr=1, set_base=6, set_count=1)
    chip.enable(0b0001, restart=0b0001)
    pending, samples = [0x11, 0x22, 0x33], []
    for cyc in range(3000):
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        if cyc == 2000:
            chip.host(WR_TXF, 0, 0, 0x44)
        uo, _, _ = chip.step()
        samples.append(uo)
    tx = [u & 1 for u in samples]
    de = [(u >> 1) & 1 for u in samples]
    assert uart_decode(tx, 32) == [0x11, 0x22, 0x33, 0x44]
    first = tx.index(1)                                   # line idle high after reset
    lows = [i for i in range(first, len(tx)) if tx[i] == 0]
    assert all(de[i] for i in lows), "DE must be high whenever the line is driven low"
    assert de[-1] == 0 and de[1990] == 0, "DE must drop when idle"


PEC_CFG = dict(I2C_CFG, crc_poly=0x07, crc_width=8, crc_snoop_in=1)


def test_smbus_pec():
    chip = Chip()
    chip.load(0, prog("i2c_controller_pec.asm"), **PEC_CFG)
    chip.enable(0b0001, restart=0b0001)
    tgt = I2CTarget(addr=0x50, pec=True)
    A = 0x50 << 1
    # SMBus Write Byte with PEC: the engine's CRC unit computes the PEC
    rx = i2c_run(chip, tgt, [i2c_pec_word(A, start=True, pec_reset=True),
                             i2c_pec_word(0x10), i2c_pec_word(0xAB)])
    pec = chip.host(RD_DBG, 0, 5)
    assert pec == crc8_smbus([A, 0x10, 0xAB]), hex(pec)
    rx += i2c_run(chip, tgt, [i2c_pec_word(pec, stop=True)])
    assert [w & 1 for w in rx] == [0, 0, 0, 0]
    assert tgt.mem[0x10] == 0xAB and ("byte", pec) in tgt.log
    # SMBus Read Byte with PEC: CRC over all bytes incl. the received PEC must be 0
    rx = i2c_run(chip, tgt, [i2c_pec_word(A, start=True, pec_reset=True), i2c_pec_word(0x10),
                             i2c_pec_word(A | 1, start=True), i2c_pec_word(0xFF, ack_bit=0),
                             i2c_pec_word(0xFF, ack_bit=1, stop=True)])
    assert (rx[3] >> 1) & 0xFF == 0xAB
    assert (rx[4] >> 1) & 0xFF == crc8_smbus([A, 0x10, A | 1, 0xAB])
    assert chip.host(RD_DBG, 0, 5) == 0


def i2c_target_run(chip, host, ops, cycles, half=20):
    results = []
    gen = i2c_controller_gen(ops, half, results)
    pulls = next(gen)
    for _ in range(cycles):
        _, uio_out, uio_oe = chip.outputs()
        t_sda = bool(uio_oe & 1) and not (uio_out & 1)
        t_scl = bool(uio_oe & 2) and not (uio_out & 2)
        sda = 0 if (pulls[0] or t_sda) else 1
        scl = 0 if (pulls[1] or t_scl) else 1
        pulls = gen.send((sda, scl))
        chip.step(uio_in=sda | (scl << 1))
        while chip.eng[0].rxf and len(chip.eng[0].txf) < 4:
            r = host.on_rx(chip.host(RD_RXF, 0))
            if r is not None:
                chip.host(WR_TXF, 0, 0, r)
    return results


# divider 2 on Chameleon (v1: 1): at divider 1 the taken jumps of the SCL poll loop cost one
# more clock each, so the SDA sample comes after the controller's SDA change
I2CT_CFG = dict(clkdiv_int=2, in_base=12, out_base=12, out_count=1, jmp_pin=13, side_base=13, out_shr=1)


def test_i2c_target():
    chip = Chip()
    chip.load(0, prog("i2c_target.asm"), **I2CT_CFG)
    chip.enable(0b0001, restart=0b0001)
    host = I2CTargetHost(addr=0x42)
    A = 0x42 << 1
    ops = [("start",), ("write", A), ("write", 0x05), ("write", 0x11), ("write", 0x22), ("stop",),
           ("start",), ("write", A), ("write", 0x05), ("start",), ("write", A | 1),
           ("read", 0), ("read", 1), ("stop",),
           ("start",), ("write", 0x20 << 1), ("stop",)]
    res = i2c_target_run(chip, host, ops, 60000, half=40)
    assert res == [0, 0, 0, 0, 0, 0, 0, 0x11, 0x22, 1], res
    assert host.mem[5:7] == bytes([0x11, 0x22])
    assert host.events.count("Sr") == 1 and host.events.count("P") >= 3


USB_CFG = dict(clkdiv_int=2, clkdiv_frac=128, out_base=5, out_count=2, set_base=5, set_count=2,
               in_base=5, out_shr=1, autopull=1, pull_thresh=8)


def test_usb_ls_tx():
    chip = Chip()
    chip.load(0, prog("usb_ls_tx.asm"), **USB_CFG)
    chip.enable(0b0001, restart=0b0001)
    data = [0x01, 0xFF, 0xFF, 0x00, 0x7E, 0x3F]           # long runs of 1s force stuffing
    pkts = [usb_packet(0x3, data), usb_packet(0x2)]       # DATA0, ACK handshake
    pending, levels = list(pkts[0]), []
    for cyc in range(4000):
        if cyc == 2600:
            pending = list(pkts[1])
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        uo, _, _ = chip.step()
        levels.append((uo & 1, (uo >> 1) & 1))
    got = usb_ls_decode(levels[10:], cpb=20)
    assert [p for p, _ in got] == [pkts[0][1:], pkts[1][1:]], got
    assert all(1.5 <= eop <= 2.5 for _, eop in got), got
    body = got[0][0][1:]
    assert usb_crc16(body[:-2]) == body[-2] | (body[-1] << 8)
    assert levels[-1] == (0, 1)                            # back to J


CAN_TX_CFG = dict(clkdiv_int=6, out_base=5, out_count=1, set_base=5, set_count=1, jmp_pin=0,
                  out_shr=1, autopull=1, pull_thresh=16)
CAN_RX_CFG = dict(clkdiv_int=6, in_base=0, jmp_pin=0, in_shr=1, autopush=1, push_thresh=16)


def can_run(chip, node, words, cycles, loop_delay=3):
    from collections import deque
    pending, rx, delay = list(words), {0: [], 1: []}, deque([1] * loop_delay)
    for _ in range(cycles):
        uo, _, _ = chip.outputs()
        bus = (uo & 1) & node.drive
        node.step(bus)
        delay.append(bus)
        rxd = delay.popleft()
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        chip.step(ui_in=rxd << 3)
        for e in (0, 1):
            while chip.eng[e].rxf:
                rx[e].append(chip.host(RD_RXF, e))
    raw = [(w >> k) & 1 for w in rx[1] for k in range(16)]
    return rx[0], can_decode(raw)


def can_chip():
    chip = Chip()
    chip.load(0, prog("can_tx.asm"), **CAN_TX_CFG)
    chip.load(1, prog("can_rx.asm"), **CAN_RX_CFG)
    chip.enable(0b0011, restart=0b0011)
    return chip


def test_can_tx_ack_and_monitor():
    chip, node = can_chip(), CANNode(60, ack=True, bus_at_start=0)
    words, _ = can_tx_words(0x123, [0xDE, 0xAD, 0xBE, 0xEF])
    res, frames = can_run(chip, node, words, 9000)
    assert res == [0xFFFF], res                            # sent and ACKed
    assert node.received == [(0x123, [0xDE, 0xAD, 0xBE, 0xEF], True)]
    assert frames == [(0x123, [0xDE, 0xAD, 0xBE, 0xEF], True, 0)], frames


def test_can_no_ack():
    chip, node = can_chip(), CANNode(60, ack=False, bus_at_start=0)
    res, _ = can_run(chip, node, can_tx_words(0x7FF, [])[0], 6000)
    assert res == [0xFFFE], res


def test_can_arbitration_lost():
    chip = can_chip()
    node = CANNode(60, ack=True, send=(0x100, [0x55]), bus_at_start=0)
    words, ours = can_tx_words(0x123, [0x01])
    import protocols
    theirs = protocols.can_stuff(protocols.can_frame_bits(0x100, [0x55])) + [1]
    first = next(i for i in range(len(ours)) if ours[i] == 1 and theirs[i] == 0)
    res, frames = can_run(chip, node, words, 9000)
    assert res == [len(ours) - 1 - first], (res, len(ours) - 1 - first)
    assert frames and frames[0][:3] == (0x100, [0x55], True), frames


# ------------------------------------------------------------------ line coder (LINECODE)
from protocols import (hdlc_frame, hdlc_decode_wave, hdlc_rx_frames,  # noqa: E402
                       can_parse_destuffed, manchester_frame, manchester_find,
                       manchester_decode_wave)

USB_LC_TX = dict(clkdiv_int=2, clkdiv_frac=128, out_base=5, set_base=5, set_count=2,
                 out_shr=1, autopull=1, pull_thresh=8, linecode=2, stuff_n=6, lc_diff=1)
USB_LC_RX = dict(clkdiv_int=2, clkdiv_frac=128, in_base=0, in_shr=1, autopush=1,
                 push_thresh=8, linecode=2, stuff_n=6)


def loop_run(chip, feeds, cycles, loop=lambda uo: (uo & 1), rx_engines=(1,)):
    """Run with uo[0] looped back to ui[3] (engine pin 0); feeds: {eng: [(cycle, word)]}."""
    pend = {e: list(ws) for e, ws in feeds.items()}
    rx = {e: [] for e in rx_engines}
    levels = []
    for cyc in range(cycles):
        uo, _, _ = chip.outputs()
        levels.append(uo)
        for e, ws in pend.items():
            while ws and ws[0][0] <= cyc and len(chip.eng[e].txf) < 4:
                chip.host(WR_TXF, e, 0, ws.pop(0)[1])
        chip.step(ui_in=loop(uo) << 3)
        for e in rx_engines:
            while chip.eng[e].rxf:
                rx[e].append(chip.host(RD_RXF, e))
    return levels, rx


def test_usb_lc_tx_and_rx():
    chip = Chip()
    chip.load(0, prog("usb_ls_tx_lc.asm"), **USB_LC_TX)
    chip.load(1, prog("usb_ls_rx.asm"), **USB_LC_RX)
    chip.enable(0b0011, restart=0b0011)
    data = [0x01, 0xFF, 0xFF, 0x00, 0x7E, 0x3F, 0xFC]        # long 1-runs: stuffing
    pkts = [usb_packet(0x3, data), usb_packet(0x2)]
    feed = [(0, b) for b in pkts[0]] + [(3000, b) for b in pkts[1]]
    levels, rx = loop_run(chip, {0: feed}, 4600)
    got = usb_ls_decode([(v & 1, (v >> 1) & 1) for v in levels[10:]], cpb=20)
    assert [p for p, _ in got] == [pkts[0][1:], pkts[1][1:]], got   # independent decoder
    assert all(1.5 <= eop <= 2.5 for _, eop in got), got
    w = rx[1]
    assert w[0] == 0xFFFF
    split, cur = [], []
    for x in w[1:]:
        if x == 0xFFFF:
            split.append(cur)
            cur = []
        else:
            cur.append(x >> 8)
    assert split == [pkts[0], pkts[1]], split                    # SYNC included
    assert len(prog("usb_ls_tx_lc.asm").words) < len(prog("usb_ls_tx.asm").words)


HDLC_TX = dict(clkdiv_int=2, out_base=5, set_base=5, set_count=1, out_shr=1, autopull=1,
               pull_thresh=8, linecode=1, stuff_n=5)
HDLC_RX = dict(clkdiv_int=2, in_base=0, in_shr=1, autopush=1, push_thresh=8, linecode=1,
               stuff_n=5)


def test_hdlc_tx_rx():
    chip = Chip()
    chip.load(0, prog("hdlc_tx.asm"), **HDLC_TX)
    chip.load(1, prog("hdlc_rx.asm"), **HDLC_RX)
    chip.enable(0b0011, restart=0b0011)
    f1 = hdlc_frame([0xFF, 0x03, 0x7E, 0xFF, 0x00, 0x7D])   # flag and 1-runs in the data
    f2 = hdlc_frame([0x01, 0x13, 0xF8])
    feed = [(0, b) for b in f1] + [(1500, b) for b in f2]
    levels, rx = loop_run(chip, {0: feed}, 3200)
    wave = [v & 1 for v in levels]
    assert hdlc_decode_wave(wave, 16) == [f1, f2]               # independent decoder
    assert hdlc_rx_frames(rx[1]) == [f1, f2], rx[1]


def test_can_rx_destuffed():
    chip = Chip()
    chip.load(0, prog("can_tx.asm"), **CAN_TX_CFG)
    chip.load(1, prog("can_rx_lc.asm"), clkdiv_int=6, in_base=0, in_shr=1, autopush=1,
              push_thresh=8, linecode=1, stuff_n=5, stuff_any=1)
    chip.enable(0b0011, restart=0b0011)
    node = CANNode(60, ack=True, bus_at_start=0)
    words, _ = can_tx_words(0x0F0, [0x00, 0x00, 0xFF, 0xFF, 0x55])   # stuffing-heavy
    from collections import deque
    pending, rx, delay = list(words), [], deque([1] * 3)
    for _ in range(9000):
        uo, _, _ = chip.outputs()
        bus = (uo & 1) & node.drive
        node.step(bus)
        delay.append(bus)
        rxd = delay.popleft()
        if pending and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pending.pop(0))
        chip.step(ui_in=rxd << 3)
        while chip.eng[1].rxf:
            rx.append(chip.host(RD_RXF, 1))
        while chip.eng[0].rxf:
            chip.host(RD_RXF, 0)
    assert rx[0] == 0xFFFF and rx.count(0xFFFF) == 2, [hex(w) for w in rx]
    body = rx[1:rx.index(0xFFFF, 1)]
    bits = [(w >> (8 + k)) & 1 for w in body for k in range(8)]
    assert can_parse_destuffed(bits) == (0x0F0, [0x00, 0x00, 0xFF, 0xFF, 0x55], True)


def test_manchester_lc_tx():
    chip = Chip()
    chip.load(0, prog("manchester_tx_lc.asm"), out_base=5, out_shr=1, autopull=1,
              pull_thresh=8, linecode=3)
    chip.enable(0b0001, restart=0b0001)
    payload = [0xA7, 0x00, 0xFF, 0x3C]
    feed = [(0, b) for b in manchester_frame(payload)]
    levels, _ = loop_run(chip, {0: feed}, 600, rx_engines=())
    bits = manchester_decode_wave([v & 1 for v in levels], 2)   # 2 clocks per half bit
    assert manchester_find(bits, nbytes=len(payload)) == payload


def test_linecode_rx_errors_restart_program():
    """A stuff error drops the partial byte, sets IRQ and jumps to WRAP_BOTTOM."""
    chip = Chip()
    chip.load(1, prog("hdlc_rx.asm"), **HDLC_RX)
    chip.enable(0b0010, restart=0b0010)
    wave = [1] * 40 + [0] * 16 + [1] * 16 * 12                 # a 0, then 12 ones
    rx = []
    for lvl in wave:
        chip.step(ui_in=lvl << 3)
        while chip.eng[1].rxf:
            rx.append(chip.host(RD_RXF, 1))
    assert chip.eng[1].irq and rx == [0xFFFF, 0xFFFF], rx


# ------------------------------------------------------------------ Phase 3 protocols
import protocols as P  # noqa: E402


def tx_run(chip, eng, words, cycles, ui=lambda outs: (0, 0), at=None):
    """Feed words into one engine (optionally [(cycle, word)]), record uo every clock."""
    feed = list(at) if at is not None else [(0, w) for w in words]
    levels = []
    for cyc in range(cycles):
        while feed and feed[0][0] <= cyc and len(chip.eng[eng].txf) < 4:
            chip.host(WR_TXF, eng, 0, feed.pop(0)[1])
        ui_in, uio_in = ui(chip.outputs())
        uo, _, _ = chip.step(ui_in, uio_in)
        levels.append(uo)
    return levels


def new_chip(eng, name, **cfg):
    chip = Chip()
    chip.load(eng, prog(name), **cfg)
    chip.enable(1 << eng, restart=1 << eng)
    return chip


def bit(levels, k):
    return [(v >> k) & 1 for v in levels]


def test_dmx512():
    chip = new_chip(0, "dmx512_tx.asm", clkdiv_int=2, out_base=5, out_count=1, set_base=5,
                    set_count=1, out_shr=1)
    p1, p2 = [0, 10, 20, 255, 0x55, 0xAA], [0, 1, 2]
    lv = tx_run(chip, 0, None, 3600, at=[(0, b) for b in p1] + [(2400, b) for b in p2])
    assert P.dmx_decode(bit(lv, 0), 8) == [p1, p2]


def test_lin_master():
    chip = new_chip(0, "lin_master.asm", clkdiv_int=2, out_base=5, out_count=1, set_base=5,
                    set_count=1, out_shr=1)
    w1, f1 = P.lin_words(0x10, [0x55, 0x93, 0xE5])
    w2, f2 = P.lin_words(0x3C, [0x01, 0x02])
    lv = tx_run(chip, 0, None, 4400, at=[(0, w) for w in w1] + [(2200, w) for w in w2])
    assert P.lin_decode(bit(lv, 0), 16) == [f1, f2]


def test_midi_on_uart_tx():
    chip = new_chip(0, "uart_tx.asm", clkdiv_int=1, out_base=5, out_count=1, side_base=5,
                    out_shr=1)
    msgs = [0x90, 0x3C, 0x7F, 0x80, 0x3C, 0x00]                 # note on / note off
    lv = tx_run(chip, 0, msgs, 700)
    assert [b for b, _ in P.uart_frames(bit(lv, 0), 8)] == msgs


MODBUS_CFG = dict(clkdiv_int=2, out_base=5, out_count=1, set_base=5, set_count=1, out_shr=1, crc_poly=0x8005,
                  crc_init=0xFFFF, crc_width=16)


def test_modbus_rtu_crc_appended():
    chip = new_chip(0, "modbus_rtu_tx.asm", **MODBUS_CFG)
    f1, f2 = [0x01, 0x03, 0x00, 0x00, 0x00, 0x0A], [0x11, 0x06, 0x00, 0x01, 0x00, 0x03]
    lv = tx_run(chip, 0, None, 5200, at=[(0, b) for b in f1] + [(2800, b) for b in f2])
    got = [b for b, _ in P.uart_frames(bit(lv, 0), 16, stop=2)]
    c1, c2 = P.modbus_crc(f1), P.modbus_crc(f2)
    assert got == f1 + [c1 & 0xFF, c1 >> 8] + f2 + [c2 & 0xFF, c2 >> 8], [hex(b) for b in got]
    assert (c1 & 0xFF, c1 >> 8) == (0xC5, 0xCD)                   # spec example


def test_wiegand26():
    chip = new_chip(0, "wiegand_tx.asm", clkdiv_int=2, set_base=5, set_count=2, autopull=1,
                    pull_thresh=16)
    bits = P.wiegand26(123, 45678)
    lv = tx_run(chip, 0, P.wiegand_words(bits), 2 * (26 * 210 + 200))
    got = P.wiegand_decode(bit(lv, 0), bit(lv, 1))
    assert P.wiegand26_check(got) == (123, 45678)


def test_dali_forward_frame():
    chip = new_chip(0, "dali_tx.asm", clkdiv_int=2, out_base=5, out_count=1, set_base=5,
                    set_count=1, linecode=3)
    lv = tx_run(chip, 0, [0xFF90, 0x0105], 2000)
    assert P.dali_decode(bit(lv, 0), 16) == [0xFF90, 0x0105]


def test_i2s_stereo():
    chip = new_chip(0, "i2s_tx.asm", out_base=5, out_count=1, side_base=6, autopull=1,
                    pull_thresh=16)
    samples = [0x1234, 0xABCD, 0x8001, 0x7FFE, 0x0F0F, 0xF0F0]    # R, L, R, L, ...
    # a receiver locks on the first WS edge, so the host starts with one dummy word
    lv = tx_run(chip, 0, [0] + samples + [0, 0], 360)
    got = P.i2s_decode(bit(lv, 1), bit(lv, 2), bit(lv, 0))
    want = [("L" if i % 2 == 0 else "R", s) for i, s in enumerate(samples)]
    assert got[:6] == want, got


def test_quadrature_decoder():
    chip = new_chip(0, "quadrature.asm", in_base=0)
    steps = [1] * 9 + [-1] * 4 + [1, -1, 1, 1] + [-1] * 7
    wave = iter(P.quad_wave(steps, hold=14))
    rx = []
    for _ in range(len(steps) * 14 + 60):
        a, b = next(wave, (None, None)) if True else (0, 0)
        if a is None:
            a, b = last
        last = (a, b)
        chip.step(ui_in=(a | (b << 1)) << 3)
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0) & 3)
    assert len(rx) == len(steps) and P.quad_count(rx) == sum(steps)


def test_pwm_servo():
    chip = new_chip(0, "pwm.asm", clkdiv_int=2, set_base=5, set_count=1)
    periods = [(30, 70), (100, 20), (5, 5)]
    words = [w for h, l in periods for w in (h - 2, l - 6)]
    lv = bit(tx_run(chip, 0, words, 800), 0)[::2]                 # one sample per tick
    runs, cur, n = [], lv[0], 0
    for v in lv:
        if v == cur:
            n += 1
        else:
            runs.append((cur, n))
            cur, n = v, 1
    highs = [n for v, n in runs if v == 1]
    lows = [n for v, n in runs[1:] if v == 0]
    assert highs[:3] == [h for h, _ in periods], highs
    assert lows[:2] == [l for _, l in periods[:2]], lows


def test_dshot600():
    chip = new_chip(0, "dshot.asm", set_base=5, set_count=1, autopull=1, pull_thresh=16)
    frames = [P.dshot_frame(1046), P.dshot_frame(48, 1), P.dshot_frame(2047)]
    lv = tx_run(chip, 0, None, 1200, at=[(0, frames[0]), (300, frames[1]), (700, frames[2])])
    assert P.dshot_decode(bit(lv, 0), 1) == frames


def test_microwire_93c46():
    chip = new_chip(0, "microwire.asm", clkdiv_int=2, side_base=6, out_base=7, out_count=1,
                    in_base=0, set_base=8, set_count=1)
    ee = P.EEPROM93C46()
    ewen, _ = P.microwire_cmd(0b00, 0b110000)
    wr, _ = P.microwire_cmd(0b01, 5, 0xBEEF)
    rd, cmdlen = P.microwire_cmd(0b10, 5, start_first=True)     # READ: start bit first
    words = []
    for cmd in (ewen, wr, rd):
        words += [(b << 8) | (1 if i == len(cmd) - 1 else 0) for i, b in enumerate(cmd)]
    rx = []
    pend = list(words)
    for _ in range(3000):
        uo, _, _ = chip.outputs()
        ee.step((uo >> 3) & 1, (uo >> 1) & 1, (uo >> 2) & 1)        # CS, SK, SI
        if pend and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, pend.pop(0))
        chip.step(ui_in=ee.so << 3)
        while chip.eng[0].rxf:
            rx.append(chip.host(RD_RXF, 0) & 0xFF)
    assert ee.mem[5] == 0xBEEF
    rbits = [(b >> (7 - k)) & 1 for b in rx[-len(rd):] for k in range(8)]
    assert rbits[cmdlen] == 0                                     # dummy 0
    assert sum(rbits[cmdlen + 1 + k] << (15 - k) for k in range(16)) == 0xBEEF


def test_rc5_on_ir_tx():
    """RC-5 (36 kHz, bi-phase) on the NEC transmitter program: only host data changes."""
    chip = Chip()
    chip.load(0, prog("ir_tx.asm"), clkdiv_int=2, set_base=5, set_count=1, out_shr=1)
    chip.load(1, prog("pulse_capture.asm"), clkdiv_int=4, in_base=0, jmp_pin=0)
    chip.enable(0b0011, restart=0b0011)
    irr = IRReceiver(window=40)
    words, bits = P.rc5_words(0x05, 0x35, toggle=1)

    def dev(outs):
        return irr.step(outs[0] & 1) << 3, 0
    rx, _ = run_chip(chip, 30000, dev, [(0, w) for w in words], rx_engines=(1,))
    assert P.rc5_decode(rx[1]) == (0x05, 0x35, 1)


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS  {name}")
            except Exception as ex:                       # noqa: BLE001
                failed += 1
                print(f"FAIL  {name}: {ex!r}")
    sys.exit(1 if failed else 0)
