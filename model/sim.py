"""Cycle-accurate golden model of Chameleon (docs/spec.md).

One call to Chip.step() == one rising edge of clk. The RTL must match this model cycle
for cycle (pins, PC, X, Y, OSR, ISR, FIFOs, CRC, FLAGS).

The instruction memory (256 x 32 per engine) is an SRAM macro in the RTL. The engine
executes from an instruction register; the SRAM reads one instruction ahead (the
predicted next PC). The model keeps only the timing of that pipeline (fetch state
EMPTY / LOAD / FULL and the read address `fa`); the instruction itself is imem[pc].

Timing rules (RTL must follow):
  * Inputs pass a 2-flop synchronizer: engines see pad values from 2 cycles earlier.
  * Each engine advances only on its divider tick: tick when acc+256 >= div.
  * Side-set is applied when an instruction issues, even if it then stalls.
  * Delay ticks start after the instruction completes (not while stalled).
  * FLAGS written in cycle c are visible to all engines in cycle c+1;
    if engines write the same flag in one cycle, the higher engine index wins.
  * Pin conflicts: the highest engine index that has ever driven a pin owns it.
  * Pin-write counts (OUT_COUNT, SET_COUNT) clamp to 20 (the pin count).
  * CRC is pipelined: bits fed by an instruction are absorbed on the NEXT clock
    (at most 8 per instruction: the first 8 wire bits);
    an instruction reading CRC sees the value before that clock's update.
  * WR_IMEM is ignored while the engine is enabled.
  * Host EXEC / STEP run their instruction in the cycle AFTER the transaction.
  * Fetch: an instruction can issue only when the fetch state is FULL. Completing with the
    predicted next PC (next PC with wrap, or the target of an unconditional JMP) keeps
    FULL. Any other PC change (taken conditional JMP, OUT/MOV PC, error vector, EXEC jump)
    is a redirect: one LOAD clock follows. A host IMEM write empties the pipeline
    (EMPTY, then LOAD, then FULL). A tick (delay 0) or STEP that falls due while not FULL
    is kept and issues on the first FULL clock.
  * A host RX FIFO read frees its slot for the engine from the next cycle on.
  * Host transactions: see Chip.cycle.
"""
from collections import deque

W = 32
MASK = (1 << W) - 1
NPINS = 20
FIFO_DEPTH = 4
IMEM_DEPTH = 256
PC_MASK = IMEM_DEPTH - 1
EMPTY, LOAD, FULL = range(3)                  # fetch pipeline state

# Host commands
WR_IMEM, WR_CFG, WR_TXF, RD_RXF, RD_STATUS, CTRL, EXEC, STEP, RD_DBG = range(1, 10)

# Config fields: name -> (register, lsb, width)
CFG_FIELDS = {
    "clkdiv_int":  (0, 0, 16), "clkdiv_frac": (0, 16, 8),
    "out_base":    (1, 0, 5),  "out_count":   (1, 5, 5),  "in_base":    (1, 10, 5),
    "set_base":    (1, 15, 5), "set_count":   (1, 20, 5), "side_base":  (1, 25, 5),
    "side_count":  (2, 0, 2),  "side_pindir": (2, 2, 1),  "jmp_pin":    (2, 3, 5),
    "out_shr":     (2, 8, 1),  "in_shr":      (2, 9, 1),
    "autopull":    (2, 10, 1), "autopush":    (2, 11, 1),
    "pull_thresh": (2, 12, 5), "push_thresh": (2, 17, 5),
    "wrap_bottom": (3, 0, 9),  "wrap_top":    (3, 9, 9),
    "crc_poly":    (4, 0, 32), "crc_init":    (5, 0, 32),
    "crc_width":   (6, 0, 6),  "crc_snoop_in": (6, 6, 1),
    "linecode":    (7, 0, 2),  "stuff_n":     (7, 2, 4),  "stuff_any":  (7, 6, 1),
    "lc_diff":     (7, 7, 1),
}
N_CFG_REGS = 8


def bitrev(v):
    return int(f"{v & MASK:032b}"[::-1], 2)


def decode(instr):
    """(op, delay, side_en, side_val, args) of a 32-bit instruction."""
    return instr >> 29, (instr >> 24) & 31, (instr >> 23) & 1, (instr >> 20) & 7, instr & 0xFFFFF


def is_jmp_always(instr):
    return (instr >> 29) & 7 == 0 and (instr >> 16) & 15 == 0


def nbits(field):
    """Bit count field (6 bits): 1..32, 0 and 33..63 mean 32."""
    return field if 1 <= field <= 32 else 32


class Engine:
    def __init__(self, idx, chip):
        self.idx, self.chip = idx, chip
        self.imem = [0] * IMEM_DEPTH
        self.regs = [0] * N_CFG_REGS
        self.regs[0] = 1                      # CLKDIV_INT = 1 -> tick every clock
        self.enabled = False
        self.pending = None                   # host EXEC/STEP, executed this cycle
        self.txf, self.rxf = deque(), deque()
        self.restart()

    # ---------- state ----------
    def restart(self):
        self.pc = 0
        self.fst, self.fa, self.late = LOAD, 0, False
        self.x = self.y = 0
        self.osr, self.osr_cnt = 0, 32        # empty
        self.isr, self.isr_cnt = 0, 0
        self.delay = 0
        self.acc = 0
        self.crc, self.crc_on = 0, False
        self.crc_pend = None
        self.crc_read = 0
        self.irq = False
        self.lc_reset(0)
        self.txf.clear()
        self.rxf.clear()

    def f(self, name):
        r, lsb, w = CFG_FIELDS[name]
        return (self.regs[r] >> lsb) & ((1 << w) - 1)

    @property
    def clkdiv(self):
        return (self.f("clkdiv_int") or 65536) * 256 + self.f("clkdiv_frac")

    @property
    def pull_thresh(self):
        return self.f("pull_thresh") or 32

    @property
    def push_thresh(self):
        return self.f("push_thresh") or 32

    @property
    def crc_width(self):
        return nbits(self.f("crc_width"))

    @property
    def crc_mask(self):
        return (1 << self.crc_width) - 1

    # ---------- line coder ----------
    def lc_reset(self, level):
        self.lc_lvl, self.lc_run, self.lc_last = level & 1, 0, 0
        self.lc_stuff, self.lc_half, self.lc_h1 = 0, 0, 0

    def lc_emit(self, raw=None, level=None):
        mode = self.f("linecode")
        if mode == 1:
            self.lc_lvl = raw
        elif mode == 2:
            if raw == 0:
                self.lc_lvl ^= 1
        else:
            self.lc_lvl = level
        diff = self.f("lc_diff")
        self.chip.drive(self.idx, self.f("out_base"), 2 if diff else 1,
                        self.lc_lvl | ((self.lc_lvl ^ 1) << 1))

    def lc_count(self, bit):
        if self.f("stuff_any"):
            self.lc_run = min(15, self.lc_run + 1) if bit == self.lc_last else 1
        else:
            self.lc_run = min(15, self.lc_run + 1) if bit else 0
        self.lc_last = bit
        n = self.f("stuff_n")
        if n and self.lc_run >= n:
            self.lc_stuff = 1

    def jmp_pin_cond(self):
        p = self.chip.pin_in(self.f("jmp_pin"))
        return p == self.lc_lvl if self.f("linecode") else p == 1

    def lc_stuff_bit(self):
        return (self.lc_last ^ 1) if self.f("stuff_any") else 0

    def lc_after_stuff(self, bit):
        self.lc_stuff, self.lc_last = 0, bit
        self.lc_run = 1 if self.f("stuff_any") else 0

    # ---------- helpers ----------
    def read_pins(self, base, n):
        v = 0
        for i in range(n):
            v |= self.chip.pin_in((base + i) % NPINS) << i
        return v

    # CRC is stored LEFT-aligned (MSB at bit 31).
    def crc_align(self, v):
        return ((v & self.crc_mask) << (W - self.crc_width)) & MASK

    def crc_value(self, raw=None):
        return (self.crc if raw is None else raw) >> (W - self.crc_width)

    def crc_feed(self, bit):
        top = (self.crc >> (W - 1)) & 1
        self.crc = (self.crc << 1) & MASK
        if top ^ bit:
            self.crc ^= self.crc_align(self.f("crc_poly"))

    def shift_out(self, n):
        mask = (1 << n) - 1
        if self.f("out_shr"):
            data = self.osr & mask
            self.osr >>= n
            wire = [(data >> i) & 1 for i in range(n)]
        else:
            data = (self.osr >> (W - n)) & mask
            self.osr = (self.osr << n) & MASK
            wire = [(data >> (n - 1 - i)) & 1 for i in range(n)]
        self.osr_cnt = min(W, self.osr_cnt + n)
        if self.crc_on and not self.f("crc_snoop_in"):
            self.crc_pend = wire[:8]                 # CRC absorbs up to 8 bits per instruction
        return data

    def shift_in(self, v, n):
        v &= (1 << n) - 1
        if self.f("in_shr"):
            self.isr = ((self.isr >> n) | (v << (W - n))) & MASK
        else:
            self.isr = ((self.isr << n) | v) & MASK
        self.isr_cnt = min(W, self.isr_cnt + n)
        if self.crc_on and self.f("crc_snoop_in"):
            self.crc_pend = [(v >> i) & 1 for i in range(min(n, 8))]

    # ---------- clocking ----------
    def seq(self, p):
        if p == self.f("wrap_top") & PC_MASK:
            return self.f("wrap_bottom") & PC_MASK
        return (p + 1) & PC_MASK

    def predict(self, pc):
        """Predicted next PC after the instruction at pc (fetch pipeline)."""
        w = self.imem[pc]
        return w & PC_MASK if is_jmp_always(w) else self.seq(pc)

    def clock(self):
        self.crc_read = self.crc
        pend, self.crc_pend = self.crc_pend, None
        if pend:
            for b in pend:
                self.crc_feed(b)
        kind = instr = None
        if self.pending is not None:          # host EXEC/STEP (engine must be disabled)
            kind, instr = self.pending
            self.pending = None
        tick = False
        if kind is None and self.enabled:
            self.acc += 256
            if self.acc >= self.clkdiv:
                self.acc -= self.clkdiv
                tick = True
        ready = self.fst == FULL
        pc0 = self.pc
        pt = self.predict(pc0) if ready else None
        adv = redirect = fast = False
        if kind == "exec":
            done, take = self.tick(instr)
            redirect = done and take
        else:
            if kind == "step":
                self.delay = 0
            if tick and self.delay > 0:
                self.delay -= 1
            elif tick or kind == "step" or self.late:
                if ready:
                    self.late = False
                    done, take = self.tick(None)
                    adv = done
                    if adv:
                        fast = self.fa == pt and (is_jmp_always(self.imem[pc0]) or not take)
                        redirect = not fast
                else:
                    self.late = True
        # fetch pipeline
        if redirect:
            self.fst, self.fa = LOAD, self.pc
        elif fast:
            self.fa = self.predict(self.pc)
        elif self.fst == FULL:
            self.fa = pt
        elif self.fst == LOAD:
            self.fst, self.fa = FULL, self.predict(self.pc)
        else:
            self.fst, self.fa = LOAD, self.pc

    def tick(self, forced):
        """Issue one instruction (forced = host EXEC word). Returns (completed, took a jump)."""
        instr = forced if forced is not None else self.imem[self.pc]
        op, delay, side_en, sv, args = decode(instr)
        sc = self.f("side_count")
        if sc and side_en:
            self.chip.drive(self.idx, self.f("side_base"), sc, sv & ((1 << sc) - 1),
                            dirs=self.f("side_pindir"))
        stalled, next_pc = self.execute(op, args)
        if stalled:
            return False, False
        if forced is not None:
            if next_pc is not None:
                self.pc = next_pc
            return True, next_pc is not None
        self.delay = delay
        if next_pc is not None:
            self.pc = next_pc
        else:
            self.pc = self.seq(self.pc)
        return True, next_pc is not None

    # ---------- instructions ----------
    def execute(self, op, args):
        """Returns (stalled, next_pc or None)."""
        chip = self.chip
        if op == 0:                                            # JMP
            cond, addr = (args >> 16) & 15, args & PC_MASK      # 9-bit field, 8 bits used
            take = [True, self.x == 0, self.x != 0, self.y == 0, self.y != 0,
                    self.x != self.y, self.jmp_pin_cond(),
                    self.osr_cnt < self.pull_thresh
                    or (self.lc_stuff and self.f("linecode") in (1, 2))] [cond & 7]
            if cond & 8:
                take = False                                   # reserved conditions: never
            if cond == 2:
                self.x = (self.x - 1) & MASK
            if cond == 4:
                self.y = (self.y - 1) & MASK
            return False, addr if take else None
        if op == 1:                                            # WAIT
            pol, src, idx = (args >> 19) & 1, (args >> 17) & 3, args & 31
            if src == 0:
                val = chip.pin_in((self.f("in_base") + idx) % NPINS)
            elif src == 1:
                val = chip.pin_in(idx % NPINS)
            elif src == 2:
                val = (chip.flags_q >> (idx & 7)) & 1
            else:
                return False, None
            if val != pol:
                return True, None
            if src == 2 and pol == 1:
                chip.flag_write(idx & 7, 0)
            return False, None
        if op == 2:                                            # IN
            src, n = (args >> 16) & 15, nbits(args & 63)
            if self.f("linecode") and src == 0 and n == 1:
                return self.lc_in()
            will_push = self.f("autopush") and min(W, self.isr_cnt + n) >= self.push_thresh
            if will_push and len(self.rxf) >= FIFO_DEPTH:
                return True, None
            srcs = [self.read_pins(self.f("in_base"), n), self.x, self.y, 0,
                    self.isr, self.osr, self.crc_value(self.crc_read), 0]
            v = srcs[src] if src < 8 else 0
            self.shift_in(v, n)
            if will_push:
                self.rxf.append(self.isr)
                self.isr, self.isr_cnt = 0, 0
            return False, None
        if op == 3:                                            # OUT
            dst, n = (args >> 16) & 15, nbits(args & 63)
            if self.f("linecode") and dst == 0 and n == 1:
                return self.lc_out()
            if self.f("autopull") and self.osr_cnt >= self.pull_thresh:
                if not self.txf:
                    return True, None
                self.osr, self.osr_cnt = self.txf.popleft(), 0
            data = self.shift_out(n)
            if dst == 0:
                chip.drive(self.idx, self.f("out_base"), self.f("out_count"), data)
            elif dst == 1:
                self.x = data
            elif dst == 2:
                self.y = data
            elif dst == 4:
                chip.drive(self.idx, self.f("out_base"), self.f("out_count"), data, dirs=True)
            elif dst == 5:
                return False, data & PC_MASK
            elif dst == 6:
                self.isr, self.isr_cnt = data, n
            return False, None
        if op == 4:                                            # PUSH / PULL
            pull, iff, blk = (args >> 19) & 1, (args >> 18) & 1, (args >> 17) & 1
            if pull:
                if iff and self.osr_cnt < self.pull_thresh:
                    return False, None
                if self.txf:
                    self.osr = self.txf.popleft()
                elif blk:
                    return True, None
                else:
                    self.osr = self.x
                self.osr_cnt = 0
            else:
                if iff and self.isr_cnt < self.push_thresh:
                    return False, None
                if len(self.rxf) < FIFO_DEPTH:
                    self.rxf.append(self.isr)
                elif blk:
                    return True, None
                self.isr, self.isr_cnt = 0, 0
            return False, None
        if op == 5:                                            # MOV
            dst, mop, src = (args >> 16) & 15, (args >> 14) & 3, (args >> 10) & 15
            srcs = [self.read_pins(self.f("in_base"), W), self.x, self.y, 0,
                    0 if self.txf else MASK, self.isr, self.osr, self.crc_value(self.crc_read)]
            v = srcs[src] if src < 8 else 0
            if mop == 1:
                v = ~v & MASK
            elif mop == 2:
                v = bitrev(v)
            if dst == 0:
                chip.drive(self.idx, self.f("out_base"), self.f("out_count"), v)
            elif dst == 1:
                self.x = v
            elif dst == 2:
                self.y = v
            elif dst == 3:
                chip.drive(self.idx, self.f("out_base"), self.f("out_count"), v, dirs=True)
            elif dst == 4:
                self.crc = self.crc_align(v)
            elif dst == 5:
                return False, v & PC_MASK
            elif dst == 6:
                self.isr, self.isr_cnt = v, 0
            elif dst == 7:
                self.osr, self.osr_cnt = v, 0
            return False, None
        if op == 6:                                            # SET
            dst, d = (args >> 16) & 15, args & 0xFFFF
            if dst == 0:
                chip.drive(self.idx, self.f("set_base"), self.f("set_count"), d)
            elif dst == 1:
                self.x = d
            elif dst == 2:
                self.y = d
            elif dst == 4:
                chip.drive(self.idx, self.f("set_base"), self.f("set_count"), d, dirs=True)
            return False, None
        # op == 7: SYS
        sub, idx = (args >> 16) & 15, args & 7
        if sub == 0:
            chip.flag_write(idx, 1)
        elif sub == 1:
            chip.flag_write(idx, 0)
        elif sub == 2:
            self.crc = self.crc_align(self.f("crc_init"))
        elif sub == 3:
            self.crc_on = True
        elif sub == 4:
            self.crc_on = False
        elif sub == 5:
            self.irq = True
        elif sub == 6:
            self.lc_reset(args & 1)
        return False, None

    # ---------- line-coded OUT pins, 1 / IN pins, 1 ----------
    def lc_out(self):
        mode = self.f("linecode")
        if mode != 3 and self.lc_stuff:
            raw = self.lc_stuff_bit()
            self.lc_emit(raw=raw)
            self.lc_after_stuff(raw)
            return False, None
        if self.f("autopull") and self.osr_cnt >= self.pull_thresh:
            if not self.txf:
                return True, None
            self.osr, self.osr_cnt = self.txf.popleft(), 0
        b = (self.osr & 1) if self.f("out_shr") else (self.osr >> (W - 1)) & 1
        if mode == 3 and not self.lc_half:
            self.lc_emit(level=b ^ 1)
            self.lc_half = 1
            return False, None
        self.shift_out(1)
        if mode == 3:
            self.lc_emit(level=b)
            self.lc_half = 0
        else:
            self.lc_emit(raw=b)
            self.lc_count(b)
        return False, None

    def lc_error(self):
        self.irq = True
        self.isr, self.isr_cnt = 0, 0
        return False, self.f("wrap_bottom") & PC_MASK

    def lc_in(self):
        mode = self.f("linecode")
        s = self.chip.pin_in(self.f("in_base") % NPINS)
        if mode == 3 and not self.lc_half:
            self.lc_h1, self.lc_half, self.lc_lvl = s, 1, s
            return False, None
        bit = s if mode != 2 else int(s == self.lc_lvl)
        if mode != 3 and self.lc_stuff:
            self.lc_lvl = s
            err = bit != self.lc_stuff_bit()
            self.lc_after_stuff(bit)
            if err:
                return self.lc_error()
            return False, None
        will_push = self.f("autopush") and min(W, self.isr_cnt + 1) >= self.push_thresh
        if will_push and len(self.rxf) >= FIFO_DEPTH:
            return True, None
        if mode == 3:
            self.lc_half, self.lc_lvl = 0, s
            if self.lc_h1 == s:
                return self.lc_error()
        else:
            self.lc_lvl = s
            self.lc_count(bit)
        self.shift_in(bit, 1)
        if will_push:
            self.rxf.append(self.isr)
            self.isr, self.isr_cnt = 0, 0
        return False, None


class Chip:
    """Top level: N engines, pin mux, synchronizers, flags, host command interface."""

    def __init__(self, n_engines=3):
        self.n = n_engines
        self.eng = [Engine(i, self) for i in range(n_engines)]
        self.flags_q = self.flags_d = 0
        self.sync1 = [0] * NPINS
        self.sync2 = [0] * NPINS
        self.out_val = [[0] * NPINS for _ in range(n_engines)]
        self.out_own = [[False] * NPINS for _ in range(n_engines)]
        self.oe_val = [[0] * NPINS for _ in range(n_engines)]
        self.oe_own = [[False] * NPINS for _ in range(n_engines)]
        self.ncycle = 0

    # ---------- pins ----------
    def pin_in(self, i):
        return self.sync2[i % NPINS]

    def drive(self, e, base, count, value, dirs=False):
        for k in range(min(count, NPINS)):
            p = (base + k) % NPINS
            if dirs:
                self.oe_val[e][p], self.oe_own[e][p] = (value >> k) & 1, True
            else:
                self.out_val[e][p], self.out_own[e][p] = (value >> k) & 1, True

    def resolved(self):
        val, oe = [0] * NPINS, [0] * NPINS
        for p in range(NPINS):
            for e in reversed(range(self.n)):
                if self.out_own[e][p]:
                    val[p] = self.out_val[e][p]
                    break
            for e in reversed(range(self.n)):
                if self.oe_own[e][p]:
                    oe[p] = self.oe_val[e][p]
                    break
        return val, oe

    def outputs(self):
        """(uo_out[6:0], uio_out, uio_oe) as seen on the chip pins."""
        val, oe = self.resolved()
        uo = sum(val[5 + k] << k for k in range(7))
        uio_out = sum(val[12 + k] << k for k in range(8))
        uio_oe = sum(oe[12 + k] << k for k in range(8))
        return uo, uio_out, uio_oe

    def flag_write(self, idx, v):
        if v:
            self.flags_d |= 1 << idx
        else:
            self.flags_d &= ~(1 << idx)

    # ---------- clock ----------
    def step(self, ui_in=0, uio_in=0):
        val, _ = self.resolved()
        raw = [0] * NPINS
        for k in range(5):
            raw[k] = (ui_in >> (3 + k)) & 1
        for k in range(7):
            raw[5 + k] = val[5 + k]
        for k in range(8):
            raw[12 + k] = (uio_in >> k) & 1
        self.flags_d = self.flags_q
        for e in self.eng:
            e.clock()
        self.flags_q = self.flags_d
        self.sync2, self.sync1 = self.sync1, raw
        self.ncycle += 1
        return self.outputs()

    # ---------- canonical cycle: one host transaction + one clock edge ----------
    PRE_CMDS = (RD_RXF, RD_STATUS, RD_DBG)   # applied before the edge
    # EXEC / STEP are applied after the edge: the instruction runs in the next cycle

    def cycle(self, ui_in=0, uio_in=0, op=None):
        """One clock cycle with an optional host op (cmd, eng, addr, data).
        Returns (outputs, read_data). This ordering is what the RTL implements."""
        rdata = None
        pop_after = None
        if op is not None and op[0] == RD_RXF:
            # read the head before the edge, pop it after: the freed slot is usable by the
            # engine only from the next cycle
            e = self.eng[op[1]] if op[1] < self.n else None
            rdata = e.rxf[0] if e is not None and e.rxf else 0
            pop_after = e if e is not None and e.rxf else None
        elif op is not None and op[0] in self.PRE_CMDS:
            rdata = self.host(*op)
        self.step(ui_in, uio_in)
        if pop_after is not None:
            pop_after.rxf.popleft()
            op = None
        if op is not None and op[0] not in self.PRE_CMDS and op[0] != RD_RXF:
            self.host(*op)
        return self.outputs(), rdata

    # ---------- host interface (transaction level) ----------
    def host(self, cmd, eng=0, addr=0, data=0):
        e = self.eng[eng] if eng < self.n else None
        if e is None and cmd not in (RD_STATUS, CTRL):
            return 0
        if cmd == WR_IMEM:
            if not e.enabled:
                e.imem[addr & PC_MASK] = data & MASK
                e.fst = EMPTY
        elif cmd == WR_CFG:
            if addr < N_CFG_REGS:
                e.regs[addr] = data & MASK
        elif cmd == WR_TXF:
            if len(e.txf) < FIFO_DEPTH:
                e.txf.append(data & MASK)
        elif cmd == RD_RXF:
            return e.rxf.popleft() if e.rxf else 0
        elif cmd == RD_STATUS:
            s = 0
            for i, en in enumerate(self.eng):
                s |= (len(en.txf) >= FIFO_DEPTH) << i
                s |= bool(en.rxf) << (4 + i)
                s |= en.irq << (8 + i)
            return s
        elif cmd == CTRL:
            for i, en in enumerate(self.eng):
                if (data >> (4 + i)) & 1:
                    en.restart()
                en.enabled = bool((data >> i) & 1)
        elif cmd == EXEC:
            e.pending = ("exec", data & MASK)
        elif cmd == STEP:
            e.pending = ("step", 0)
        elif cmd == RD_DBG:
            counts = len(e.txf) | (len(e.rxf) << 4) | (int(e.irq) << 8) | (int(e.enabled) << 9)
            return [e.pc, e.x, e.y, e.osr, e.isr, e.crc_value(), self.flags_q, counts][addr & 7]
        return 0

    # ---------- convenience (built on host commands only) ----------
    def configure(self, eng, **fields):
        regs = list(self.eng[eng].regs)
        for name, v in fields.items():
            r, lsb, w = CFG_FIELDS[name]
            regs[r] = (regs[r] & ~(((1 << w) - 1) << lsb)) | ((v & ((1 << w) - 1)) << lsb)
        for r, v in enumerate(regs):
            if v != self.eng[eng].regs[r]:
                self.host(WR_CFG, eng, r, v)

    def load(self, eng, prog, **fields):
        for i, w in enumerate(prog.words):
            self.host(WR_IMEM, eng, i, w)
        self.configure(eng, wrap_bottom=prog.wrap_bottom, wrap_top=prog.wrap_top,
                       side_count=prog.side_count, side_pindir=prog.side_pindir, **fields)

    def enable(self, mask, restart=0):
        self.host(CTRL, data=(restart << 4) | mask)
