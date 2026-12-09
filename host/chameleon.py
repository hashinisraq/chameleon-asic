# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Host driver for Chameleon (tt_um_hashinisraq_chameleon).

Talks to the chip through its SPI port (mode 0, MSB first, docs/spec.md section 5):
a frame is a 16-bit header [15:12] CMD [11:9] ENG [8:0] ADDR, then any number of 32-bit
data words while CS_N stays low (a burst). MISO carries the 16-bit status during the
header and the read data of each word.

The same API runs on:
  - SimTransport: the cycle-accurate golden model (model/sim.py), no hardware needed;
  - SpiTransport: real silicon, given a function that exchanges one CS-framed byte string
    over SPI (MicroPython machine.SPI on the demo board's RP2350, spidev on Linux, ...).

v1 word format: load(..., v1_words=True) lets programs written for the 16-bit v1 chip
(tt-protocol-emulator) use their v1 host words unchanged: a 16-bit word is moved to the
upper half where bits are shifted at the top end (TX words of a program with OUT and
OUT_SHR = 0, RX words of a program with IN and IN_SHR = 1), and RX words are cut to 16
bits.

Kept MicroPython-compatible: no dataclasses, no typing, standard library only.
"""

NOP, WR_IMEM, WR_CFG, WR_TXF, RD_RXF, RD_STATUS, CTRL, EXEC, STEP, RD_DBG = range(10)

# Config register fields: name -> (register, lsb, width). Mirrors model/sim.py CFG_FIELDS.
CFG_FIELDS = {
    "clkdiv_int": (0, 0, 16), "clkdiv_frac": (0, 16, 8),
    "out_base": (1, 0, 5), "out_count": (1, 5, 5), "in_base": (1, 10, 5),
    "set_base": (1, 15, 5), "set_count": (1, 20, 5), "side_base": (1, 25, 5),
    "side_count": (2, 0, 2), "side_pindir": (2, 2, 1), "jmp_pin": (2, 3, 5),
    "out_shr": (2, 8, 1), "in_shr": (2, 9, 1),
    "autopull": (2, 10, 1), "autopush": (2, 11, 1),
    "pull_thresh": (2, 12, 5), "push_thresh": (2, 17, 5),
    "wrap_bottom": (3, 0, 9), "wrap_top": (3, 9, 9),
    "crc_poly": (4, 0, 32), "crc_init": (5, 0, 32),
    "crc_width": (6, 0, 6), "crc_snoop_in": (6, 6, 1),
    "linecode": (7, 0, 2), "stuff_n": (7, 2, 4), "stuff_any": (7, 6, 1), "lc_diff": (7, 7, 1),
}
N_CFG_REGS = 8
N_ENGINES = 3
IMEM_WORDS = 256
FIFO_DEPTH = 4
MASK32 = 0xFFFFFFFF

# Engine pin numbers (what OUT_BASE, IN_BASE, ... take) for each chip pin.
PIN = {}
for _i in range(5):
    PIN["ui%d" % (_i + 3)] = _i            # ui[3..7]   -> engine pins 0..4 (inputs)
for _i in range(7):
    PIN["uo%d" % _i] = _i + 5              # uo[0..6]   -> engine pins 5..11 (outputs)
for _i in range(8):
    PIN["uio%d" % _i] = _i + 12            # uio[0..7]  -> engine pins 12..19 (bidirectional)

DBG = {"pc": 0, "x": 1, "y": 2, "osr": 3, "isr": 4, "crc": 5, "flags": 6, "counts": 7}


def pin(p):
    """Engine pin number from a chip pin name ('uo0', 'uio3', ...) or a number."""
    return PIN[p] if isinstance(p, str) else int(p)


def clock_divider(f_clk, tick_hz):
    """(clkdiv_int, clkdiv_frac) for a tick rate: divider = f_clk / tick_hz, 8-bit fraction."""
    div = int(round(f_clk * 256.0 / tick_hz))
    if div < 256:
        raise ValueError("tick rate %.0f Hz is above f_clk" % tick_hz)
    if div >= 65536 * 256:
        raise ValueError("tick rate %.0f Hz is too slow" % tick_hz)
    return div >> 8, div & 0xFF


def pack_lsb_words(data):
    """Bytes packed LSB first into 32-bit words (byte 0 in bits 7:0)."""
    data = list(data)
    out = []
    for k in range(0, len(data), 4):
        w = 0
        for i, b in enumerate(data[k:k + 4]):
            w |= (b & 0xFF) << (8 * i)
        out.append(w)
    return out


def usb_stuffed_bits(data):
    """Line bits of a USB packet (bytes LSB first, SYNC included) after bit stuffing."""
    n = run = 0
    for b in data:
        for i in range(8):
            n += 1
            if (b >> i) & 1:
                run += 1
                if run == 6:
                    n, run = n + 1, 0
            else:
                run = 0
    return n


# ------------------------------------------------------------------ frame format
def encode_frame(cmd, eng=0, addr=0, words=()):
    """Bytes the host sends in one CS-low frame: header + 32-bit words, MSB first."""
    h = ((cmd & 0xF) << 12) | ((eng & 0x7) << 9) | (addr & 0x1FF)
    out = bytearray([h >> 8, h & 0xFF])
    for w in words:
        w &= MASK32
        out.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
    return bytes(out)


def decode_frame(rx):
    """(status, [read words]) from the bytes received in the same frame."""
    status = (rx[0] << 8) | rx[1]
    words = []
    for i in range(2, len(rx) - 3, 4):
        words.append((rx[i] << 24) | (rx[i + 1] << 16) | (rx[i + 2] << 8) | rx[i + 3])
    return status, words


def program_uses(words):
    """(uses OUT, uses IN) of an assembled program (opcode in bits [31:29])."""
    ops = set((w >> 29) & 7 for w in words)
    return 3 in ops, 2 in ops


class ChameleonError(Exception):
    pass


class Chameleon:
    """High-level host API. Engine numbers are 0..2."""

    def __init__(self, transport, n_engines=N_ENGINES):
        self.t = transport
        self.n = n_engines
        self.status_word = 0
        self.regs = [[0] * N_CFG_REGS for _ in range(n_engines)]
        self.enabled = 0
        self.v1 = [None] * n_engines        # (shift TX, shift RX) in v1 word format, or None

    # ---------------- raw frames ----------------
    def frame(self, cmd, eng=0, addr=0, words=()):
        """One CS-low frame. Returns (status, [read data per word])."""
        status, out = decode_frame(self.t.frame(encode_frame(cmd, eng, addr, words)))
        self.status_word = status
        return status, out

    def status(self):
        """Status: [2:0] TX FIFO full, [6:4] RX FIFO not empty, [10:8] IRQ (per engine)."""
        return self.frame(NOP)[0]

    def tx_full(self, eng):
        return bool(self.status_word >> eng & 1)

    def rx_ready(self, eng, refresh=True):
        if refresh:
            self.status()
        return bool(self.status_word >> (4 + eng) & 1)

    def irq(self, eng, refresh=True):
        if refresh:
            self.status()
        return bool(self.status_word >> (8 + eng) & 1)

    def counts(self, eng):
        """(tx words queued, rx words waiting, irq, enabled) of an engine."""
        c = self.debug(eng, "counts")
        return c & 7, (c >> 4) & 7, bool(c >> 8 & 1), bool(c >> 9 & 1)

    # ---------------- program and config ----------------
    def configure(self, eng, **fields):
        """Set config fields (names from CFG_FIELDS); all 8 registers go in one burst."""
        regs = self.regs[eng]
        for name, v in fields.items():
            if name not in CFG_FIELDS:
                raise ChameleonError("unknown config field %r" % name)
            r, lsb, w = CFG_FIELDS[name]
            m = ((1 << w) - 1) << lsb
            regs[r] = (regs[r] & ~m) | ((int(v) << lsb) & m)
        self.frame(WR_CFG, eng, 0, regs)

    def _field(self, eng, name):
        r, lsb, w = CFG_FIELDS[name]
        return (self.regs[eng][r] >> lsb) & ((1 << w) - 1)

    def load(self, eng, program, v1_words=False, **fields):
        """Stop the engine, write the program (one burst) and its config (one burst).
        program: object or dict with words, wrap_bottom, wrap_top, side_count, side_pindir
        (what model/asm.py assemble() returns). Unset fields reset to 0, clkdiv_int
        defaults to 1. v1_words: use the v1 16-bit host word format (see module doc)."""
        g = program.get if isinstance(program, dict) else (lambda k, d=0: getattr(program, k, d))
        words = list(g("words"))
        if len(words) > IMEM_WORDS:
            raise ChameleonError("program has %d instructions (max %d)" % (len(words), IMEM_WORDS))
        self.stop(eng)
        self.frame(WR_IMEM, eng, 0, words)
        self.regs[eng] = [0] * N_CFG_REGS
        cfg = {"clkdiv_int": 1, "wrap_bottom": g("wrap_bottom", 0),
               "wrap_top": g("wrap_top", len(words) - 1), "side_count": g("side_count", 0),
               "side_pindir": int(g("side_pindir", 0))}
        cfg.update(fields)
        self.configure(eng, **cfg)
        if v1_words:
            uses_out, uses_in = program_uses(words)
            self.v1[eng] = (uses_out and not self._field(eng, "out_shr"),
                            uses_in and bool(self._field(eng, "in_shr")))
        else:
            self.v1[eng] = None

    def set_enabled(self, mask, restart=0):
        self.enabled = mask & ((1 << self.n) - 1)
        self.frame(CTRL, 0, 0, [((restart & 0x7) << 4) | self.enabled])

    def start(self, eng, restart=True):
        """Enable an engine (restart: PC to 0, FIFOs and registers cleared)."""
        self.set_enabled(self.enabled | (1 << eng), (1 << eng) if restart else 0)

    def stop(self, eng):
        self.set_enabled(self.enabled & ~(1 << eng))

    # ---------------- FIFOs ----------------
    def _tx_word(self, eng, w):
        v = self.v1[eng]
        return ((w & 0xFFFF) << 16) if (v is not None and v[0]) else w & MASK32

    def _rx_word(self, eng, w):
        v = self.v1[eng]
        if v is None:
            return w
        return ((w >> 16) if v[1] else w) & 0xFFFF

    def write(self, eng, words, timeout=100000):
        """Queue TX words: each burst fills the free FIFO slots, waiting while it is full."""
        if isinstance(words, int):
            words = [words]
        todo, idle = [self._tx_word(eng, w) for w in words], 0
        while todo:
            free = FIFO_DEPTH - self.counts(eng)[0]
            if free <= 0:
                idle += 1
                if idle > timeout:
                    raise ChameleonError("engine %d TX FIFO stays full" % eng)
                self.t.idle(64)
                continue
            self.frame(WR_TXF, eng, 0, todo[:free])
            todo = todo[free:]

    write_all = write

    def read_all(self, eng):
        """All RX words waiting now (one burst)."""
        n = self.counts(eng)[1]
        if not n:
            return []
        return [self._rx_word(eng, w) for w in self.frame(RD_RXF, eng, 0, [0] * n)[1]]

    def read(self, eng):
        """Pop one RX word, or None if the RX FIFO is empty."""
        if not self.rx_ready(eng):
            return None
        return self._rx_word(eng, self.frame(RD_RXF, eng, 0, [0])[1][0])

    def read_n(self, eng, n, timeout=100000):
        """Wait for exactly n RX words."""
        out, idle = [], 0
        while len(out) < n:
            got = self.read_all(eng)[:n - len(out)]
            if not got:
                idle += 1
                if idle > timeout:
                    raise ChameleonError("engine %d: got %d of %d RX words" % (eng, len(out), n))
                self.t.idle(64)
            out += got
        return out

    # ---------------- debug ----------------
    def exec_instr(self, eng, instr):
        """Execute one 32-bit instruction on a stopped engine (debug / bring-up)."""
        self.frame(EXEC, eng, 0, [instr])

    def step(self, eng):
        """Run the instruction at the PC of a stopped engine."""
        self.frame(STEP, eng, 0, [0])

    def debug(self, eng, what):
        """Read pc, x, y, osr, isr, crc, flags or counts."""
        return self.frame(RD_DBG, eng, DBG[what], [0])[1][0]

    def debug_all(self, eng):
        """All 8 debug registers in one burst, as a dict."""
        vals = self.frame(RD_DBG, eng, 0, [0] * 8)[1]
        names = sorted(DBG, key=DBG.get)
        return dict(zip(names, vals))

    def crc(self, eng):
        return self.debug(eng, "crc")

    def wait(self, clocks):
        """Let the chip run for a number of clock cycles (sleeps on hardware)."""
        self.t.idle(clocks)


# ------------------------------------------------------------------ transports
class SpiTransport:
    """Real chip. spi_frame(bytes) -> bytes does one CS-framed, mode-0, MSB-first exchange
    (SCK <= f_clk / 8). Example (MicroPython on the RP2350):

        spi = machine.SPI(0, baudrate=4_000_000, polarity=0, phase=0)
        cs = machine.Pin(CS_PIN, machine.Pin.OUT, value=1)
        def frame(b):
            r = bytearray(len(b)); cs(0); spi.write_readinto(b, r); cs(1); return r
        chip = Chameleon(SpiTransport(frame, f_clk=50_000_000))
    """

    def __init__(self, spi_frame, f_clk=50000000, sleep_us=None):
        self.spi_frame, self.f_clk = spi_frame, f_clk
        if sleep_us is None:
            try:
                import time
                sleep_us = getattr(time, "sleep_us", None) or (lambda us: time.sleep(us / 1e6))
            except ImportError:
                sleep_us = lambda us: None  # noqa: E731
        self.sleep_us = sleep_us

    def frame(self, tx):
        return self.spi_frame(tx)

    def idle(self, clocks):
        us = clocks * 1000000 // self.f_clk
        if us:
            self.sleep_us(us)


class SimTransport:
    """The cycle-accurate model behind the SPI frame protocol, with the RTL's frame
    semantics: status snapshot when CS_N falls; every word starts with a read prefetch
    (RD_RXF reads the head without popping) and completes as one transaction (an RD_RXF
    pops only if the FIFO was not empty when the word started); ADDR auto-increments
    for WR_IMEM, WR_CFG and RD_DBG.

    sck_div: chip clocks per SCK period (>= 8). device(chip) is called every clock and
    returns (pins_lo, uio_in): pins_lo = engine input pins 0..4 (ui[3..7]),
    uio_in = uio[7:0]; it can read the outputs with chip.outputs().
    """

    AUTO_INC = (WR_IMEM, WR_CFG, RD_DBG)

    def __init__(self, n_engines=N_ENGINES, sck_div=8, device=None, model_dir=None):
        import os
        import sys
        here = os.path.dirname(os.path.abspath(__file__))
        sys.path.insert(0, model_dir or os.path.join(here, "..", "model"))
        import sim
        self.sim = sim
        self.chip = sim.Chip(n_engines)
        self.sck_div = sck_div
        self.device = device
        self.clock = 0

    def idle(self, clocks):
        for _ in range(clocks):
            pins_lo, uio_in = self.device(self.chip) if self.device else (0, 0)
            self.chip.step(ui_in=(pins_lo & 0x1F) << 3, uio_in=uio_in)
            self.clock += 1

    def _peek(self, cmd, eng, addr):
        c = self.chip
        if cmd == RD_RXF:
            e = c.eng[eng] if eng < c.n else None
            return (e.rxf[0] if e is not None and e.rxf else 0), bool(e is not None and e.rxf)
        if cmd in (RD_STATUS, RD_DBG):
            return c.host(cmd, eng, addr) & MASK32, False
        return 0, False

    def frame(self, tx):
        status = self.chip.host(self.sim.RD_STATUS) & 0xFFFF
        self.idle(4 + 16 * self.sck_div)                 # CS_N setup + header
        h = (tx[0] << 8) | tx[1]
        cmd, eng, addr = h >> 12, (h >> 9) & 7, h & 0x1FF
        rx = bytearray([status >> 8, status & 0xFF])
        for i in range(2, len(tx) - 3, 4):
            data = (tx[i] << 24) | (tx[i + 1] << 16) | (tx[i + 2] << 8) | tx[i + 3]
            rd, was_nonempty = self._peek(cmd, eng, addr)
            self.idle(32 * self.sck_div)
            if cmd == RD_RXF:
                if was_nonempty:
                    self.chip.host(RD_RXF, eng)
            elif cmd not in (NOP, RD_STATUS, RD_DBG) and (eng < self.chip.n or cmd == CTRL):
                self.chip.host(cmd, eng, addr, data)
            if cmd in self.AUTO_INC:
                addr = (addr + 1) & 0x1FF
            rx.extend([(rd >> 24) & 0xFF, (rd >> 16) & 0xFF, (rd >> 8) & 0xFF, rd & 0xFF])
        self.idle(8)                                     # CS_N high between frames
        return bytes(rx)


def assemble_file(path, model_dir=None):
    """Assemble a .asm file with model/asm.py (PC only)."""
    import os
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, model_dir or os.path.join(here, "..", "model"))
    from asm import assemble
    with open(path) as fh:
        return assemble(fh.read())
