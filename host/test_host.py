# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Host driver tests: chameleon.py + drivers.py on the cycle-accurate model, through the
same SPI frame protocol (bursts) the real chip uses.  Run: python3 host/test_host.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "model"))

from chameleon import Chameleon, SimTransport, PIN, assemble_file, encode_frame, decode_frame  # noqa: E402
from drivers import UartTx, UartRx, SpiController, I2CController  # noqa: E402
from protocols import uart_wave, I2CTarget, i2c_wired_and, SPITarget  # noqa: E402
from asm import assemble  # noqa: E402

F_CLK = 50000000


def uart_decode(samples, period):
    out, i, n = [], 0, len(samples)
    while i < n and samples[i] == 0:          # line undriven before the program starts
        i += 1
    while True:
        while i < n and samples[i] == 1:
            i += 1
        mid = i + period // 2
        if i >= n or mid + period * 9 >= n:
            return out
        out.append(sum(samples[mid + period * (k + 1)] << k for k in range(8)))
        assert samples[mid + period * 9] == 1, "framing error"
        i = mid + period * 9


class Bench:
    """External world for SimTransport: UART sink on uo0, UART source on ui3,
    I2C target on uio0/uio1, SPI target on uo1/uo2/uo3 + ui4."""

    def __init__(self, uart_in=None, i2c=None, spi=None):
        self.tx_samples = []
        self.rx_wave = list(uart_in or [])
        self.i2c, self.spi = i2c, spi

    def __call__(self, chip):
        uo, uio_out, uio_oe = chip.outputs()
        self.tx_samples.append(uo & 1)
        pins_lo = 1 if not self.rx_wave else self.rx_wave.pop(0)      # ui3 (engine pin 0)
        uio_in = 0
        if self.i2c is not None:
            sda, scl, uio_in = i2c_wired_and(uio_out, uio_oe, self.i2c)
            self.i2c.step(sda, scl)
        if self.spi is not None:
            self.spi.step((uo >> 3) & 1, (uo >> 1) & 1, (uo >> 2) & 1)   # CS uo3, SCK uo1, MOSI uo2
            pins_lo |= self.spi.miso << 1                                # MISO ui4 (engine pin 1)
        return pins_lo, uio_in


def test_pin_names_and_divider():
    from chameleon import clock_divider
    assert PIN["ui3"] == 0 and PIN["uo0"] == 5 and PIN["uio7"] == 19
    assert clock_divider(50e6, 8 * 115200) == (54, 65)           # 54.25 -> 0.002 % error


def test_debug_exec_and_readback():
    emu = Chameleon(SimTransport())
    emu.exec_instr(0, assemble("set x, 21").words[0])
    emu.exec_instr(2, assemble("set y, 9").words[0])
    assert emu.debug(0, "x") == 21 and emu.debug(2, "y") == 9
    assert emu.status() == 0


def test_uart_tx_and_rx():
    baud = 1000000                                               # 30 clocks per bit
    bench = Bench()
    emu = Chameleon(SimTransport(device=bench))
    tx = UartTx(emu, 0, tx="uo0", baud=baud)
    rx = UartRx(emu, 1, rx="ui3", baud=baud)
    bench.rx_wave = uart_wave([0x48, 0x69, 0x21], F_CLK // baud)   # "Hi!" arrives on ui3
    tx.write(b"OK!")
    emu.wait(3000)
    assert uart_decode(bench.tx_samples, F_CLK // baud) == list(b"OK!")
    assert rx.read() == b"Hi!"


def test_spi_controller_all_modes():
    for mode in range(4):
        tgt = SPITarget(mode, [0xC2, 0x20, 0x16, 0x5A])
        emu = Chameleon(SimTransport(device=Bench(spi=tgt)))
        spi = SpiController(emu, 0, sck="uo1", mosi="uo2", miso="ui4", cs="uo3", mode=mode,
                            freq=2000000)
        assert spi.transfer([0x9F, 0, 0]) == bytes([0xC2, 0x20, 0x16]), mode
        assert spi.transfer([0x05]) == bytes([0x5A]), mode
        assert [t for t in tgt.transactions if t] == [[0x9F, 0, 0], [0x05]], mode


def test_i2c_controller_register_access():
    tgt = I2CTarget(addr=0x50, stretch=5)
    emu = Chameleon(SimTransport(device=Bench(i2c=tgt)))
    i2c = I2CController(emu, 0, sda="uio0", scl="uio1", freq=400000)
    assert i2c.write(0x50, [0x10, 0xDE, 0xAD])
    assert i2c.write_read(0x50, [0x10], 2) == bytes([0xDE, 0xAD])
    assert i2c.read(0x50, 1) == bytes([0xAD])      # target pointer stays on the NACKed byte
    assert i2c.write(0x51, [0x00]) is False                         # no device: NACK
    assert tgt.mem[0x10:0x12] == bytes([0xDE, 0xAD])


def test_three_drivers_at_once():
    baud = 1000000
    tgt = I2CTarget(addr=0x3C)
    spi_tgt = SPITarget(0, [0x11, 0x22])
    bench = Bench(i2c=tgt, spi=spi_tgt)
    emu = Chameleon(SimTransport(device=bench))
    uart = UartTx(emu, 0, tx="uo0", baud=baud)
    i2c = I2CController(emu, 1, freq=400000)
    spi = SpiController(emu, 2, sck="uo1", mosi="uo2", miso="ui4", cs="uo3", freq=2000000)
    uart.write(b"go")
    assert i2c.write(0x3C, [0x00, 0x42])
    assert spi.transfer([0xAB, 0xCD]) == bytes([0x11, 0x22])
    emu.wait(2000)
    assert uart_decode(bench.tx_samples, F_CLK // baud) == list(b"go")
    assert tgt.mem[0] == 0x42


def test_generic_load_any_program():
    """A protocol without a driver: load it with ProtoEmu.load() and use raw words."""
    bench = Bench()
    emu = Chameleon(SimTransport(device=bench))
    prog = assemble_file(os.path.join(HERE, "..", "programs", "uart_tx.asm"))
    emu.load(1, prog, clkdiv_int=4, out_base=PIN["uo0"], out_count=1, side_base=PIN["uo0"],
             out_shr=1)
    emu.start(1)
    emu.write(1, 0xA5)
    emu.wait(400)
    assert uart_decode(bench.tx_samples, 32) == [0xA5]


def test_frame_format():
    """Header [15:12] CMD [11:9] ENG [8:0] ADDR, then 32-bit words, MSB first."""
    assert encode_frame(9, 2, 0x105, [0xDEADBEEF]) == bytes([0x95, 0x05, 0xDE, 0xAD, 0xBE, 0xEF])
    assert decode_frame(bytes([0x01, 0x23, 1, 2, 3, 4, 5, 6, 7, 8])) == (0x123, [0x01020304, 0x05060708])


def test_native_32bit_bursts():
    """Chameleon's own word format: 32-bit words, TX and RX in bursts, all debug registers
    in one burst, FIFO counts from the debug port."""
    emu = Chameleon(SimTransport())
    emu.load(2, assemble("pull block\nmov isr, ~osr\npush block"))
    emu.start(2)
    data = [0x12345678, 0xFFFF0000, 0x0000FFFF, 0xCAFEF00D, 0x80000001, 0x7FFFFFFE]
    emu.write(2, data)                         # 6 words: the driver waits for free slots
    got = emu.read_n(2, len(data))
    assert got == [d ^ 0xFFFFFFFF for d in data], [hex(v) for v in got]
    d = emu.debug_all(2)
    assert d["counts"] == 1 << 9 and d["osr"] == data[-1], d
    assert emu.counts(2) == (0, 0, False, True)


def test_v1_word_format():
    """v1_words=True: an MSB-first v1 program takes its v1 16-bit host words unchanged."""
    emu = Chameleon(SimTransport())
    emu.load(0, assemble("pull block\nout x, 8\nmov isr, x\npush block"), v1_words=True)
    emu.start(0)
    emu.write(0, [0xA500, 0x3C00])             # v1: byte << 8, shifted out MSB first
    assert emu.read_n(0, 2) == [0xA5, 0x3C]


def test_usb_fs_and_crc32_frame_drivers():
    """UsbFsTx at 48 MHz and Crc32FrameTx at CLKDIV 1 through the SPI frame protocol,
    decoded from the pins with the independent decoders (model/protocols.py)."""
    import zlib
    from drivers import UsbFsTx, Crc32FrameTx
    from protocols import usb_ls_decode, clocked_frames, usb_packet
    import chameleon
    import protocols
    for d in ([], [0xFF] * 7, [0x80, 0x3F, 0x00]):            # helpers agree with the model
        pk = usb_packet(0x3, d)
        assert chameleon.usb_stuffed_bits(pk) == protocols.usb_stuffed_bits(pk)
        assert chameleon.pack_lsb_words(pk) == protocols.pack_lsb_words(pk)
    levels = []

    def device(chip):
        levels.append(chip.outputs()[0])
        return 0, 0

    emu = Chameleon(SimTransport(device=device))
    usb = UsbFsTx(emu, 0, dm="uo0", f_clk=48000000)
    frm = Crc32FrameTx(emu, 2, data="uo3", bit_rate=12000000, f_clk=48000000)
    usb.send(0x3, [0xFF, 0xFF, 0x7E, 0x00, 0x3F, 0x80, 0x01, 0x02])   # 8 data bytes
    usb.send(0x2)
    frm.send(b"Chameleon!")
    emu.wait(800)
    j = next(i for i, v in enumerate(levels) if v & 3 == 2)    # from the first J (idle)
    got = usb_ls_decode([(v & 1, (v >> 1) & 1) for v in levels[j:]], cpb=4)
    assert [p for p, _ in got] == [usb_packet(0x3, [0xFF, 0xFF, 0x7E, 0x00, 0x3F, 0x80, 0x01,
                                                    0x02])[1:], usb_packet(0x2)[1:]], got
    frames = clocked_frames(levels, data_bit=3, clk_bit=4, frame_bit=5)
    assert frames == [list(b"Chameleon!") + list(zlib.crc32(b"Chameleon!").to_bytes(4, "little"))], frames


def test_batch2_packers_match_model():
    """The drivers' word builders (MicroPython code) agree with model/protocols.py."""
    import drivers as D
    import protocols as M
    for args in ((0o203, 0, 0x2ABCD, 3), (0o377, 3, 0x7FFFF, 0)):
        assert D.arinc429_word(*args) == M.arinc429_word(*args)
    msg = [("C", 0x2862), ("D", 0xBEEF)]
    assert D.mil1553_stream(msg) == M.mil1553_stream(msg)
    for pre in "BMW":
        assert D.spdif_subframe_bits(pre, 0x12345) == M.spdif_subframe_bits(pre, 0x12345)


def test_batch2_drivers_on_model():
    """SD card command line, BiSS-C read and HD44780 text through the SPI frame protocol,
    against the reference devices."""
    from drivers import SdCommand, BissC, Hd44780Lcd
    import protocols as M
    card, enc, lcd = M.SdCard(), M.BissEncoder(0x3A5A5, 18), M.Hd44780(ns_per_sample=20)
    st = {"cmd": 1, "slo": 1}

    def device(chip):
        uo, uio_out, uio_oe = chip.outputs()
        d = card.step((uo >> 0) & 1, st["cmd"])
        st["cmd"] = (uio_out & 1) if uio_oe & 1 else (1 if d is None else d)
        st["slo"] = enc.step((uo >> 1) & 1)
        lcd.step((uo >> 5) & 1, (uo >> 4) & 1, uo & 0xF)
        return st["slo"], st["cmd"]

    emu = Chameleon(SimTransport(device=device))
    sd = SdCommand(emu, 0, clk="uo0", cmd="uio0", clk_hz=3000000)
    biss = BissC(emu, 1, ma="uo1", slo="ui3", ma_hz=3000000)
    assert sd.command(0, 0, response=False) is None
    assert sd.command(8, 0x1AA) == (8, 0x1AA, True)
    assert sd.command(55, 0) == (55, 0x120, True)
    assert biss.read(18) == (0x3A5A5, 1, 1, True)
    assert card.cmds == [(0, 0), (8, 0x1AA), (55, 0)]
    emu.stop(0)
    emu.stop(1)
    lcd_drv = Hd44780Lcd(emu, 2, d4="uo0", e="uo5")      # takes over uo0-uo5
    lcd_drv.init()
    lcd_drv.write("Chameleon")
    lcd_drv.goto(1, 2)
    lcd_drv.write("BiSS ok")
    emu.wait(200000)
    assert lcd.text(0).rstrip() == "Chameleon" and lcd.text(1).rstrip() == "  BiSS ok", \
        (lcd.text(0), lcd.text(1))


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print("PASS ", name)
            except Exception as exc:  # noqa: BLE001
                fails += 1
                print("FAIL ", name, repr(exc))
    sys.exit(1 if fails else 0)
