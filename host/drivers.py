# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Ready-made protocol drivers on top of Chameleon: each one loads its program into an
engine, configures pins and clock from plain numbers (baud rate, SCL frequency, pin
names) and exposes byte-level calls. Anything not covered here works the same way with
Chameleon.load() and the TX/RX word formats documented at the top of each programs/*.asm.

The programs are the v1 ones, so the drivers load them with v1_words=True and keep the
v1 word formats. Every driver runs its engine at a divider of 2 or more, where Chameleon's
timing is identical to v1 (docs/spec.md section 4).

programs: a callable name -> assembled program. Default: assemble programs/<name>.asm
with model/asm.py (PC). On MicroPython pass a dict of pre-assembled programs
(see host/export_programs.py).
"""
from chameleon import pin, clock_divider, ChameleonError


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
