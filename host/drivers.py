# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Ready-made protocol drivers on top of Chameleon: each one loads its program into an
engine, configures pins and clock from plain numbers (baud rate, SCL frequency, pin
names) and exposes byte-level calls. Anything not covered here works the same way with
Chameleon.load() and the TX/RX word formats documented at the top of each programs/*.asm.

The UART, SPI and I2C drivers use the v1 programs, so they load them with v1_words=True
and keep the v1 word formats; they run their engine at a divider of 2 or more, where
Chameleon's timing is identical to v1 (docs/spec.md section 4). UsbFsTx and Crc32FrameTx
use programs written for Chameleon (32-bit words, timing designed for CLKDIV 1).

programs: a callable name -> assembled program. Default: assemble programs/<name>.asm
with model/asm.py (PC). On MicroPython pass a dict of pre-assembled programs
(see host/export_programs.py).
"""
from chameleon import pin, clock_divider, ChameleonError, pack_lsb_words, usb_stuffed_bits


def _default_programs():
    import os
    from chameleon import assemble_file
    here = os.path.dirname(os.path.abspath(__file__))
    cache = {}

    def get(name):
        if name not in cache:
            cache[name] = assemble_file(os.path.join(here, "..", "programs", name + ".asm"))
        return cache[name]
    return get


def _lib(programs):
    if programs is None:
        return _default_programs()
    if isinstance(programs, dict):
        return programs.__getitem__
    return programs


def _div(f_clk, tick_hz):
    i, f = clock_divider(f_clk, tick_hz)
    if i < 2:
        raise ChameleonError("tick rate %.0f Hz needs a divider of 2 or more at f_clk %.0f Hz"
                             % (tick_hz, f_clk))
    return {"clkdiv_int": i, "clkdiv_frac": f, "v1_words": True}


class UartTx:
    """8N1 transmitter (programs/uart_tx.asm), 8 ticks per bit."""

    def __init__(self, emu, eng, tx="uo0", baud=115200, f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        p = pin(tx)
        emu.load(eng, _lib(programs)("uart_tx"), out_base=p, out_count=1, side_base=p,
                 out_shr=1, **_div(f_clk, 8 * baud))
        emu.start(eng)

    def write(self, data):
        for b in data:
            self.emu.write(self.eng, b & 0xFF)


class UartRx:
    """8N1 receiver (programs/uart_rx.asm), 8x oversampling. A framing error drops the
    byte and sets the engine's IRQ status bit."""

    def __init__(self, emu, eng, rx="ui3", baud=115200, f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        p = pin(rx)
        emu.load(eng, _lib(programs)("uart_rx"), in_base=p, jmp_pin=p, in_shr=1,
                 **_div(f_clk, 8 * baud))
        emu.start(eng)

    def read(self):
        """All bytes received so far."""
        return bytes(w & 0xFF for w in self.emu.read_all(self.eng))


class SpiController:
    """SPI controller, modes 0-3, MSB first, with chip select
    (programs/spi_mode{0..3}_cs.asm). SCK = tick / 4."""

    def __init__(self, emu, eng, sck="uo1", mosi="uo2", miso="ui3", cs="uo3", mode=0,
                 freq=1000000, f_clk=50000000, programs=None):
        if mode not in (0, 1, 2, 3):
            raise ChameleonError("SPI mode must be 0..3")
        self.emu, self.eng = emu, eng
        emu.load(eng, _lib(programs)("spi_mode%d_cs" % mode), side_base=pin(sck),
                 out_base=pin(mosi), out_count=1, in_base=pin(miso), set_base=pin(cs),
                 set_count=1, **_div(f_clk, 4 * freq))
        emu.start(eng)

    def transfer(self, data):
        """One CS-framed transaction, full duplex. Returns the bytes read."""
        data = list(data)
        out = []
        for i, b in enumerate(data):
            self.emu.write(self.eng, ((b & 0xFF) << 8) | (1 if i == len(data) - 1 else 0))
            if self.emu.rx_ready(self.eng):
                out += [w & 0xFF for w in self.emu.read_all(self.eng)]
        out += [w & 0xFF for w in self.emu.read_n(self.eng, len(data) - len(out))]
        return bytes(out)


class I2CController:
    """I2C controller with clock-stretching support (programs/i2c_controller.asm).
    18 ticks per SCL period. SDA and SCL must be on uio pins with pull-ups."""

    def __init__(self, emu, eng, sda="uio0", scl="uio1", freq=100000, f_clk=50000000,
                 programs=None):
        self.emu, self.eng = emu, eng
        s = pin(sda)
        if pin(scl) != s + 1:
            raise ChameleonError("SCL must be the pin right after SDA (SET_COUNT 2)")
        emu.load(eng, _lib(programs)("i2c_controller"), set_base=s, set_count=2, out_base=s,
                 out_count=1, in_base=s, side_base=s + 1, **_div(f_clk, 18 * freq))
        emu.start(eng)

    @staticmethod
    def _word(byte, start=False, stop=False, ack_bit=1):
        return (int(start) << 15) | (int(stop) << 14) | ((byte & 0xFF) << 6) | ((ack_bit & 1) << 5)

    def _run(self, words):
        self.emu.write_all(self.eng, words)
        return self.emu.read_n(self.eng, len(words))

    def write(self, addr, data, stop=True):
        """Write bytes to a 7-bit address. Returns True if every byte was ACKed."""
        data = list(data)
        words = [self._word(addr << 1, start=True, stop=stop and not data)]
        words += [self._word(b, stop=stop and i == len(data) - 1) for i, b in enumerate(data)]
        return all((w & 1) == 0 for w in self._run(words))

    def read(self, addr, n, stop=True):
        """Read n bytes from a 7-bit address. Returns None if the address is not ACKed."""
        words = [self._word((addr << 1) | 1, start=True, stop=stop and n == 0)]
        words += [self._word(0xFF, ack_bit=1 if i == n - 1 else 0, stop=stop and i == n - 1)
                  for i in range(n)]
        rx = self._run(words)
        if rx[0] & 1:
            return None
        return bytes((w >> 1) & 0xFF for w in rx[1:])

    def write_read(self, addr, wdata, n):
        """Write (e.g. a register number), repeated START, read n bytes."""
        wdata = list(wdata)
        words = [self._word(addr << 1, start=True)] + [self._word(b) for b in wdata]
        words.append(self._word((addr << 1) | 1, start=True))
        words += [self._word(0xFF, ack_bit=1 if i == n - 1 else 0, stop=i == n - 1)
                  for i in range(n)]
        rx = self._run(words)
        if any(w & 1 for w in rx[:len(wdata) + 2]):
            return None
        return bytes((w >> 1) & 0xFF for w in rx[len(wdata) + 2:])


class UsbFsTx:
    """USB full-speed (12 Mbit/s) packet transmitter (programs/usb_fs_tx.asm): NRZI and bit
    stuffing in the line coder. Needs f_clk = 48 MHz (CLKDIV 1, 4 clocks per bit). A packet
    must fit the TX FIFO: SYNC, PID and up to 8 data bytes with CRC16."""

    def __init__(self, emu, eng, dm="uo0", f_clk=48000000, programs=None):
        if f_clk != 48000000:
            raise ChameleonError("USB full speed needs f_clk = 48 MHz")
        self.emu, self.eng = emu, eng
        p = pin(dm)                                   # D- here, D+ on the next pin
        emu.load(eng, _lib(programs)("usb_fs_tx"), out_base=p, set_base=p, set_count=2,
                 out_shr=1, autopull=1, pull_thresh=0, linecode=2, stuff_n=6, lc_diff=1,
                 clkdiv_int=1)
        emu.start(eng)

    def send(self, pid, data=None):
        """Send SYNC, PID (+ check nibble) and, for data packets, data + CRC16; then EOP."""
        pkt = [0x80, (pid & 0xF) | ((~pid & 0xF) << 4)]
        if data is not None:
            data = list(data)
            crc = usb_crc16(data)
            pkt += data + [crc & 0xFF, crc >> 8]
        words = [usb_stuffed_bits(pkt) - 1] + pack_lsb_words(pkt)
        if len(words) > 4:
            raise ChameleonError("USB packet of %d bytes does not fit the TX FIFO" % len(pkt))
        _send_whole(self.emu, self.eng, words)


def _send_whole(emu, eng, words):
    """Queue a packet so the engine starts it only when all its words are in the FIFO: the
    engine is paused while they are written (it waits at its PULL between packets), then
    resumed without restart. The SPI link is slower than the line rate."""
    if emu.counts(eng)[0]:
        emu.wait(64)                  # the engine drains a previous packet first
        while emu.counts(eng)[0]:
            emu.wait(64)
    emu.stop(eng)
    emu.write(eng, words)
    emu.start(eng, restart=False)


def usb_crc16(data):
    """USB CRC16 (poly 0x8005 reflected, init 0xFFFF, complemented)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


class Crc32FrameTx:
    """Clocked serial frames with a hardware CRC-32 trailer (programs/crc32_frame_tx.asm):
    DATA, CLK (next pin) and FRAME (pin after that); LSB first; trailer = zlib / Ethernet
    CRC-32, 4 bytes little endian. 4 ticks per bit."""

    def __init__(self, emu, eng, data="uo0", bit_rate=1000000, f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        p = pin(data)
        i, f = clock_divider(f_clk, 4 * bit_rate)
        emu.load(eng, _lib(programs)("crc32_frame_tx"), out_base=p, out_count=1,
                 side_base=p + 1, set_base=p + 2, set_count=1, out_shr=1, autopull=1,
                 pull_thresh=0, crc_poly=0x04C11DB7, crc_init=0xFFFFFFFF, crc_width=0,
                 clkdiv_int=i, clkdiv_frac=f)
        emu.start(eng)

    def send(self, payload):
        """Up to 12 bytes: the whole frame is queued before it starts (any bit rate).
        Longer frames stream through the FIFO: the bit rate must then be below what the
        SPI link delivers (about f_clk / 10 bits per second at SCK = f_clk / 8)."""
        payload = list(payload)
        words = [8 * len(payload) - 1] + pack_lsb_words(payload)
        if len(words) <= 4:
            _send_whole(self.emu, self.eng, words)
        else:
            self.emu.write(self.eng, words)


# ====================================================================== protocol batch 2
def _pack_bits(bits):
    bits = list(bits) + [0] * (-len(bits) % 32)
    out = []
    for k in range(0, len(bits), 32):
        w = 0
        for i in range(32):
            w |= bits[k + i] << i
        out.append(w)
    return out


def _divf(f_clk, tick_hz, minimum=1):
    i, f = clock_divider(f_clk, tick_hz)
    if i < minimum:
        raise ChameleonError("tick rate %.0f Hz is too fast for f_clk %.0f Hz" % (tick_hz, f_clk))
    return {"clkdiv_int": i, "clkdiv_frac": f}


def arinc429_word(label, sdi, data, ssm):
    """32-bit ARINC 429 word in transmission order (label MSB first, odd parity)."""
    bits = [(label >> (7 - i)) & 1 for i in range(8)] + [(sdi >> i) & 1 for i in range(2)]
    bits += [(data >> i) & 1 for i in range(19)] + [(ssm >> i) & 1 for i in range(2)]
    bits.append((sum(bits) + 1) & 1)
    w = 0
    for i, b in enumerate(bits):
        w |= b << i
    return w


class Arinc429Tx:
    """ARINC 429 transmitter (programs/arinc429_tx.asm): A on `a`, B on the next pin."""

    def __init__(self, emu, eng, a="uo0", bit_rate=100000, f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        p = pin(a)
        emu.load(eng, _lib(programs)("arinc429_tx"), set_base=p, set_count=2, out_base=p,
                 linecode=1, lc_diff=1, out_shr=1, **_divf(f_clk, 8 * bit_rate, 2))
        emu.start(eng)

    def send(self, label, sdi, data, ssm):
        self.emu.write(self.eng, arinc429_word(label, sdi, data, ssm))


def mil1553_stream(message):
    bits = []
    for sync, data in message:
        h = 2 if sync == "C" else 1
        bits += [h & 1, h >> 1] + [(data >> (15 - i)) & 1 for i in range(16)]
        bits.append((bin(data & 0xFFFF).count("1") + 1) & 1)
    return _pack_bits(bits + [0, 0])


class Mil1553Tx:
    """MIL-STD-1553 bus controller transmitter (programs/mil1553_tx.asm): TXB on `txb`,
    TXA on the next pin; f_clk a multiple of 8 MHz times 2 or more (48 MHz: CLKDIV 6)."""

    def __init__(self, emu, eng, txb="uo0", f_clk=48000000, programs=None):
        self.emu, self.eng = emu, eng
        p = pin(txb)
        emu.load(eng, _lib(programs)("mil1553_tx"), out_base=p, set_base=p, set_count=2,
                 linecode=3, lc_diff=1, out_shr=1, autopull=1, pull_thresh=0,
                 **_divf(f_clk, 8000000, 2))
        emu.start(eng)

    def send(self, message):
        """message: [('C' or 'D', 16-bit word)]: the words go out back to back."""
        self.emu.write(self.eng, mil1553_stream(message))


class SentTx:
    """SENT (SAE J2716) transmitter (programs/sent_tx.asm), 3 us ticks by default."""

    def __init__(self, emu, eng, out="uo0", tick_us=3.0, f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        emu.load(eng, _lib(programs)("sent_tx"), set_base=pin(out), set_count=1, out_shr=0,
                 crc_poly=0xD, crc_width=4, crc_init=0x3, **_divf(f_clk, 1e6 / tick_us, 2))
        emu.start(eng)

    def send(self, status, nibbles):
        w = status & 0xF
        for nb in nibbles:
            w = (w << 4) | (nb & 0xF)
        self.emu.write(self.eng, w << 4)


class DccTx:
    """DCC command station (programs/dcc_tx.asm): rail A on `rail_a`, B on the next pin."""

    def __init__(self, emu, eng, rail_a="uo0", f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        emu.load(eng, _lib(programs)("dcc_tx"), set_base=pin(rail_a), set_count=2, out_shr=1,
                 autopull=1, pull_thresh=0, **_divf(f_clk, 250000, 2))
        emu.start(eng)

    def send(self, address, data):
        body = [address] + list(data)
        err = 0
        for b in body:
            err ^= b
        bits = [1] * 16
        for b in body + [err]:
            bits += [0] + [(b >> (7 - i)) & 1 for i in range(8)]
        bits.append(1)
        bits += [1] * (-len(bits) % 32)
        self.emu.write(self.eng, _pack_bits(bits))


def spdif_subframe_bits(pre, sample, v=0, u=0, c=0, aux=0):
    flags = {"B": [0, 0, 1, 1, 1, 0, 0], "M": [0, 0, 1, 0, 0, 1, 1], "W": [0, 0, 1, 0, 1, 1, 0]}
    slots = [(aux >> i) & 1 for i in range(4)] + [(sample >> i) & 1 for i in range(20)]
    slots += [v, u, c]
    slots.append(sum(slots) & 1)
    return flags[pre] + slots


class SpdifTx:
    """S/PDIF transmitter (programs/spdif_tx.asm). f_clk = 49.152 MHz gives exact 48 kHz
    (CLKDIV 2); other clocks use a fractional divider (some jitter)."""

    def __init__(self, emu, eng, out="uo0", rate=48000, f_clk=49152000, programs=None):
        self.emu, self.eng, self.frame = emu, eng, 0
        emu.load(eng, _lib(programs)("spdif_tx"), out_base=pin(out), out_count=1, out_shr=1,
                 autopull=1, pull_thresh=0, **_divf(f_clk, rate * 128 * 4, 2))
        emu.start(eng)

    def play(self, frames):
        """frames: [(left, right)] 20-bit samples; channel status bits are 0."""
        bits = []
        for left, right in frames:
            bits += spdif_subframe_bits("B" if self.frame % 192 == 0 else "M", left)
            bits += spdif_subframe_bits("W", right)
            self.frame += 1
        self.emu.write(self.eng, _pack_bits(bits))


class QiTx:
    """Qi receiver-to-transmitter packets (programs/qi_tx.asm), 2 kbit/s."""

    def __init__(self, emu, eng, out="uo0", f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        emu.load(eng, _lib(programs)("qi_tx"), out_base=pin(out), out_count=1, out_shr=1,
                 autopull=1, pull_thresh=0, **_divf(f_clk, 16000, 2))
        emu.start(eng)

    def send(self, header, message, preamble=11):
        chk = header
        for m in message:
            chk ^= m
        bits = [1] * preamble
        for b in [header] + list(message) + [chk]:
            d = [(b >> i) & 1 for i in range(8)]
            bits += [0] + d + [(sum(d) + 1) & 1, 1]
        self.emu.write(self.eng, [len(bits) - 1] + _pack_bits(bits))


class SdCommand:
    """SD card command line (programs/sd_cmd.asm): CLK on `clk`, CMD on a uio pin with a
    pull-up. 400 kHz identification clock by default."""

    def __init__(self, emu, eng, clk="uo0", cmd="uio0", clk_hz=400000, f_clk=50000000,
                 programs=None):
        self.emu, self.eng = emu, eng
        c = pin(cmd)
        emu.load(eng, _lib(programs)("sd_cmd"), side_base=pin(clk), out_base=c, out_count=1,
                 set_base=c, set_count=1, in_base=c, jmp_pin=c, out_shr=0, in_shr=0,
                 crc_poly=0x09, crc_width=7, crc_init=0, **_divf(f_clk, 4 * clk_hz, 2))
        emu.start(eng)

    def command(self, index, arg, response=True):
        """Send CMDindex; returns None, or (response index, 32-bit content, CRC ok)."""
        self.emu.write(self.eng, [((0x40 | index) << 24) | (int(response) << 23), arg])
        if not response:
            return None
        head, content, crc_end, computed = self.emu.read_n(self.eng, 4)
        ok = (crc_end >> 1) == computed and crc_end & 1
        return (head >> 24) & 0x3F, content, bool(ok)


class BissC:
    """BiSS-C master (programs/biss_c.asm): MA on `ma`, SLO on `slo`."""

    def __init__(self, emu, eng, ma="uo0", slo="ui3", ma_hz=1000000, f_clk=50000000,
                 programs=None):
        self.emu, self.eng = emu, eng
        s = pin(slo)
        emu.load(eng, _lib(programs)("biss_c"), side_base=pin(ma), in_base=s, jmp_pin=s,
                 in_shr=0, crc_snoop_in=1, crc_poly=0x03, crc_width=6, crc_init=0,
                 **_divf(f_clk, 4 * ma_hz, 2))
        emu.start(eng)

    def read(self, nbits):
        """One position read: (position, nE, nW, CRC ok)."""
        self.emu.write(self.eng, nbits - 1)
        position, ew_crc, computed = self.emu.read_n(self.eng, 3)
        return (position, (ew_crc >> 7) & 1, (ew_crc >> 6) & 1,
                computed == (~ew_crc) & 0x3F)


class CecInitiator:
    """HDMI-CEC initiator (programs/hdmi_cec.asm) on a uio pin with the bus pull-up."""

    def __init__(self, emu, eng, cec="uio0", f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        p = pin(cec)
        emu.load(eng, _lib(programs)("hdmi_cec"), set_base=p, set_count=1, in_base=p,
                 out_shr=1, in_shr=1, **_divf(f_clk, 20000, 2))
        emu.start(eng)

    def send(self, blocks):
        """Send a message (header byte first); returns one ACK flag per block (True =
        acknowledged by a directly addressed follower)."""
        words = []
        for k, b in enumerate(blocks):
            bits = [1 if k == 0 else 0] + [(b >> (7 - i)) & 1 for i in range(8)]
            bits.append(1 if k == len(blocks) - 1 else 0)
            w = 0
            for i, v in enumerate(bits):
                w |= v << i
            words.append(w)
        self.emu.write(self.eng, words)
        return [not (w >> 31) for w in self.emu.read_n(self.eng, len(blocks), timeout=10 ** 6)]


class Hd44780Lcd:
    """HD44780 character LCD in 4-bit mode (programs/hd44780.asm): D4-D7 and RS on 5
    consecutive pins from `d4`, E on `e`. 1 us ticks."""

    def __init__(self, emu, eng, d4="uo0", e="uo5", f_clk=50000000, programs=None):
        self.emu, self.eng = emu, eng
        emu.load(eng, _lib(programs)("hd44780"), out_base=pin(d4), out_count=5,
                 side_base=pin(e), out_shr=1, **_divf(f_clk, 1000000, 2))
        emu.start(eng)

    @staticmethod
    def word(b, rs=0, single=False):
        long_wait = 1 if (rs == 0 and b in (0x01, 0x02, 0x03)) else 0
        return ((b >> 4) | (rs << 4) | ((b & 0xF) << 5) | (rs << 9) | (int(single) << 10)
                | (long_wait << 11))

    def init(self, lines=2):
        w = [self.word(0x30, single=True)] * 3 + [self.word(0x20, single=True)]
        w += [self.word(0x28 if lines == 2 else 0x20), self.word(0x0C), self.word(0x06),
              self.word(0x01)]
        self.emu.write(self.eng, w)

    def goto(self, line, col=0):
        self.emu.write(self.eng, self.word(0x80 | (0x40 * line + col)))

    def write(self, text):
        self.emu.write(self.eng, [self.word(ord(c), rs=1) for c in text])


class PdmMicrophone:
    """PDM microphone input (programs/pdm_mic.asm): CLK on `clk`, DATA on `data`."""

    def __init__(self, emu, eng, clk="uo0", data="ui3", pdm_hz=3072000, f_clk=50000000,
                 programs=None):
        self.emu, self.eng = emu, eng
        emu.load(eng, _lib(programs)("pdm_mic"), side_base=pin(clk), in_base=pin(data),
                 in_shr=1, autopush=1, push_thresh=0, **_divf(f_clk, 2 * pdm_hz, 2))
        emu.start(eng)

    def read_bits(self, nwords):
        """PDM samples, oldest first (32 per word)."""
        return [(w >> i) & 1 for w in self.emu.read_n(self.eng, nwords) for i in range(32)]
