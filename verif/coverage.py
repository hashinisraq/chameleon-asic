# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Functional coverage of the random lockstep test.

The RTL is compared with the golden model on every clock, so whatever the model does
during the random test, the RTL did too. This script replays the same stimulus
(verif/stimulus.py, same seeds) on the model alone, records which instruction variants,
outcomes and corner cases occur, and writes verif/coverage_report.md.

Run:  python3 verif/coverage.py            (SEEDS and CYCLES as for the RTL test)
"""
import os
import random
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
sys.path.insert(0, HERE)
import sim                                                     # noqa: E402
from stimulus import setup_ops, run_ops                        # noqa: E402

N = 3
hits = Counter()

JMP = ["always", "!x", "x--", "!y", "y--", "x!=y", "pin", "!osre"]
IN_SRC = ["pins", "x", "y", "null", "isr", "osr", "crc"]
OUT_DST = ["pins", "x", "y", "null", "pindirs", "pc", "isr"]
MOV_DST = ["pins", "x", "y", "pindirs", "crc", "pc", "isr", "osr"]
MOV_SRC = ["pins", "x", "y", "null", "status", "isr", "osr", "crc"]
MOV_OP = ["none", "invert", "bitrev"]
SET_DST = ["pins", "x", "y", "pindirs"]
SYS = ["flag set", "flag clr", "crc reset", "crc on", "crc off", "irq", "lc reset"]
WAIT_SRC = ["pin", "gpio", "flag"]


def bins():
    """Every coverage point: (group, name)."""
    b = []
    b += [("JMP taken", c) for c in JMP] + [("JMP not taken", c) for c in JMP[1:]]
    b += [("WAIT", f"{s} {p}") for s in WAIT_SRC for p in (0, 1)] + [("WAIT", "stalled")]
    b += [("IN", s) for s in IN_SRC] + [("IN", "autopush"), ("IN", "stall (RX full)"),
                                        ("IN", "line-coded")]
    b += [("OUT", d) for d in OUT_DST] + [("OUT", "autopull"), ("OUT", "stall (TX empty)"),
                                          ("OUT", "line-coded")]
    b += [("PUSH/PULL", f"{'pull' if p else 'push'}{' iff' if i else ''}"
           f"{' block' if k else ' noblock'}") for p in (0, 1) for i in (0, 1) for k in (0, 1)]
    b += [("PUSH/PULL", "push stall"), ("PUSH/PULL", "pull stall")]
    b += [("MOV", f"{d} <- {s}") for d in MOV_DST for s in MOV_SRC]
    b += [("MOV op", o) for o in MOV_OP]
    b += [("SET", d) for d in SET_DST]
    b += [("SYS", s) for s in SYS]
    b += [("count", c) for c in ("1", "2-31", "32")]
    b += [("side-set", "used"), ("delay", "1-30"), ("delay", "31")]
    b += [("line code", m) for m in ("off", "NRZ", "NRZI", "Manchester")]
    b += [("line code", "stuff bit"), ("line code", "RX error")]
    b += [("fetch", e) for e in ("prefetch hit", "redirect", "issue held over a refill",
                                 "IMEM write empties pipeline", "EXEC", "STEP")]
    b += [("host", e) for e in ("TX write to full FIFO", "RX read of empty FIFO",
                                "RD_DBG", "out-of-range engine", "CTRL restart")]
    b += [("clock", e) for e in ("divider 1", "divider >= 2", "fractional divider")]
    b += [("pins", "two engines drive one pin")]
    return b


def hit(group, name):
    hits[(group, name)] += 1


def instrument():
    E = sim.Engine
    orig_exec, orig_clock, orig_lc_error = E.execute, E.clock, E.lc_error

    def execute(self, op, args):
        sel = (args >> 16) & 15
        n = args & 63
        pre_rx, pre_tx = len(self.rxf), len(self.txf)
        lc = self.f("linecode")
        stalled, nxt = orig_exec(self, op, args)
        if op in (2, 3):
            hit("count", "32" if n in (0, 32) else "1" if n == 1 else "2-31")
            if lc and sel == 0 and n == 1:
                hit("IN" if op == 2 else "OUT", "line-coded")
            if lc and self.lc_stuff:
                hit("line code", "stuff bit")
            hit("line code", ["off", "NRZ", "NRZI", "Manchester"][lc]) if sel == 0 and n == 1 else None
        if op == 0 and sel < 8:
            hit("JMP taken" if nxt is not None else "JMP not taken", JMP[sel])
        elif op == 1 and stalled:
            hit("WAIT", "stalled")
        elif op == 1:
            src = (args >> 17) & 3
            if src < 3:
                hit("WAIT", f"{WAIT_SRC[src]} {(args >> 19) & 1}")
        elif op == 2:
            if stalled:
                hit("IN", "stall (RX full)")
            elif sel < len(IN_SRC):
                hit("IN", IN_SRC[sel])
                if len(self.rxf) > pre_rx:
                    hit("IN", "autopush")
        elif op == 3:
            if stalled:
                hit("OUT", "stall (TX empty)")
            elif sel < len(OUT_DST):
                hit("OUT", OUT_DST[sel])
                if len(self.txf) < pre_tx:
                    hit("OUT", "autopull")
        elif op == 4:
            p, i, k = (args >> 19) & 1, (args >> 18) & 1, (args >> 17) & 1
            if stalled:
                hit("PUSH/PULL", "pull stall" if p else "push stall")
            else:
                hit("PUSH/PULL", f"{'pull' if p else 'push'}{' iff' if i else ''}"
                    f"{' block' if k else ' noblock'}")
        elif op == 5:
            d, mo, s = sel, (args >> 14) & 3, (args >> 10) & 15
            if d < 8 and s < 8:
                hit("MOV", f"{MOV_DST[d]} <- {MOV_SRC[s]}")
            if mo < 3:
                hit("MOV op", MOV_OP[mo])
        elif op == 6 and sel < 4:
            hit("SET", SET_DST[sel])
        elif op == 7 and sel < len(SYS):
            hit("SYS", SYS[sel])
        return stalled, nxt

    def clock(self):
        fst0, late0, pend = self.fst, self.late, self.pending
        pc0, delay0 = self.pc, self.delay
        orig_clock(self)
        if pend is not None:
            hit("fetch", "EXEC" if pend[0] == "exec" else "STEP")
        if fst0 == sim.FULL and self.fst == sim.LOAD:
            hit("fetch", "redirect")
        if fst0 == sim.FULL and self.fst == sim.FULL and self.pc != pc0:
            hit("fetch", "prefetch hit")
        if late0 and not self.late and fst0 == sim.FULL:
            hit("fetch", "issue held over a refill")
        if self.enabled:
            d = self.clkdiv
            hit("clock", "divider 1" if d == 256 else "divider >= 2" if d >= 512 and d % 256 == 0
                else "fractional divider")
            if self.delay and self.delay != delay0:
                hit("delay", "31" if self.delay == 31 else "1-30")
            if self.f("side_count"):
                hit("side-set", "used")

    def lc_error(self):
        hit("line code", "RX error")
        return orig_lc_error(self)

    E.execute, E.clock, E.lc_error = execute, clock, lc_error

    C = sim.Chip
    orig_host = C.host

    def host(self, cmd, eng=0, addr=0, data=0):
        if eng >= self.n and cmd not in (sim.RD_STATUS, sim.CTRL, 0):
            hit("host", "out-of-range engine")
        elif cmd == sim.WR_TXF and len(self.eng[eng].txf) >= sim.FIFO_DEPTH:
            hit("host", "TX write to full FIFO")
        elif cmd == sim.RD_DBG:
            hit("host", "RD_DBG")
        elif cmd == sim.CTRL and (data >> 4) & 7:
            hit("host", "CTRL restart")
        elif cmd == sim.WR_IMEM and eng < self.n and not self.eng[eng].enabled:
            hit("fetch", "IMEM write empties pipeline")
        return orig_host(self, cmd, eng, addr, data)

    C.host = host
    orig_cycle = C.cycle

    def cycle(self, ui_in=0, uio_in=0, op=None):
        if op is not None and op[0] == sim.RD_RXF and op[1] < self.n and not self.eng[op[1]].rxf:
            hit("host", "RX read of empty FIFO")
        return orig_cycle(self, ui_in, uio_in, op)

    C.cycle = cycle
    orig_drive = C.drive
    drive_log = {}

    def drive(self, e, base, count, value, dirs=False):
        if not dirs:
            for i in range(count):
                p = (base + i) % 20
                if drive_log.get(p, e) != e:
                    hit("pins", "two engines drive one pin")
                drive_log[p] = e
        return orig_drive(self, e, base, count, value, dirs)

    C.drive = drive


def main():
    seeds = int(os.environ.get("SEEDS", "12"))
    cycles = int(os.environ.get("CYCLES", "3000"))
    instrument()
    for seed in range(seeds):
        rng = random.Random(seed)
        chip = sim.Chip(N)
        lc_heavy = seed % 2 == 1
        for op in setup_ops(rng, lc_heavy, N):
            chip.cycle(op=op)
        chip.cycle(op=(sim.CTRL, 0, 0, (((1 << N) - 1) << 4) | rng.getrandbits(N)))
        for op, pins_lo, uio in run_ops(rng, lc_heavy, N, chip, cycles):
            chip.cycle(ui_in=pins_lo << 3, uio_in=uio, op=op)
    all_bins = bins()
    missed = [b for b in all_bins if not hits[b]]
    groups = {}
    for g, n in all_bins:
        groups.setdefault(g, []).append(n)
    lines = ["# Functional coverage of the random lockstep test", "",
             f"{seeds} seeds x {cycles} cycles (as the RTL test with SEEDS=12; its default is 6).",
             f"**{len(all_bins) - len(missed)} of {len(all_bins)} coverage points hit "
             f"({100 * (len(all_bins) - len(missed)) / len(all_bins):.1f} %).**", "",
             "| Group | Hit | Points not hit |", "|---|---|---|"]
    for g, names in groups.items():
        miss = [n for n in names if not hits[(g, n)]]
        lines.append(f"| {g} | {len(names) - len(miss)} of {len(names)} | {', '.join(miss)} |")
    lines += ["", "Points not hit by the random test are covered by directed tests where noted "
              "in docs/verification.md."]
    with open(os.path.join(HERE, "coverage_report.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
