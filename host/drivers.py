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
