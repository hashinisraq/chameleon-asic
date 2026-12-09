# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Random stimulus of the lockstep test, as plain generators, so that verif/coverage.py
replays exactly the same traffic on the model (test_core.py drives it into the RTL)."""
from sim import N_CFG_REGS, IMEM_DEPTH, WR_IMEM, WR_CFG, WR_TXF, RD_RXF, RD_DBG, RD_STATUS, \
    CTRL, EXEC, STEP


def rand_word(rng, lc_heavy):
    w = rng.getrandbits(32)
    if lc_heavy:
        r = rng.random()
        sd = w & 0x1FF00000
        if r < 0.25:
            return (3 << 29) | sd | 0x1                        # out pins, 1
        if r < 0.50:
            return (2 << 29) | sd | 0x1                        # in pins, 1
        if r < 0.55:
            return (7 << 29) | sd | (6 << 16) | rng.getrandbits(1)   # lc reset 0|1
    if (w >> 29) == 1 and rng.random() < 0.85:
        # most random WAITs never complete (random pin / flag): make them other ops, so
        # the engines execute more (coverage showed 2 of 3 engine-clocks stuck in WAIT)
        w = (w & 0x1FFFFFFF) | (rng.choice([0, 2, 3, 4, 5, 5, 6, 7]) << 29)
    if rng.random() < 0.7:
        w &= ~(31 << 24)              # delay 0 mostly: random delays (avg 15 ticks) idled the engines
    if (w >> 29) == 4 and rng.random() < 0.5:
        w &= ~(1 << 17)                                        # PUSH / PULL noblock
    if rng.random() < 0.3:                                     # mostly small counts
        w = (w & ~0x3F) | rng.choice([1, 2, 3, 4, 7, 8, 16, 31, 32, 0])
    if (w >> 29) == 5 and rng.random() < 0.5:                  # MOV: defined operands
        w = (w & ~((15 << 16) | (15 << 10))) | (rng.randrange(8) << 16) | (rng.randrange(8) << 10)
    return w


def setup_ops(rng, lc_heavy, n):
    """Host transactions that load random programs and configs into all engines."""
    for e in range(n):
        for i in range(IMEM_DEPTH):
            yield (WR_IMEM, e, i, rand_word(rng, lc_heavy))
        for r in range(N_CFG_REGS):
            v = rng.getrandbits(32)
            if r == 0:
                v = rng.choice([1, 1, 2, 3, (128 << 16) | 1, (64 << 16) | 1])
            yield (WR_CFG, e, r, v)


def run_ops(rng, lc_heavy, n, model, cycles):
    """(op, pins_lo, uio) per clock: random pins and random host traffic."""
    pins_lo = uio = 0
    for _ in range(cycles):
        if rng.random() < 0.3:
            pins_lo = rng.getrandbits(5)
        if rng.random() < 0.3:
            uio = rng.getrandbits(8)
        op = None
        r = rng.random()
        e = rng.randrange(n) if rng.random() < 0.95 else rng.randrange(n, 16)
        if r < 0.20:
            op = (WR_TXF, e, 0, rng.getrandbits(32))
        elif r < 0.35:
            op = (RD_RXF, e, 0, 0)
        elif r < 0.40:
            op = (RD_DBG, e, rng.randrange(8), 0)
        elif r < 0.42:
            op = (RD_STATUS, 0, 0, 0)
        elif r < 0.43:
            reg = rng.randrange(N_CFG_REGS + 1)
            op = (WR_CFG, e, reg, rng.choice([1, 2]) if reg == 0 else rng.getrandbits(32))
        elif r < 0.45:
            op = (WR_IMEM, e, rng.randrange(IMEM_DEPTH), rand_word(rng, lc_heavy))
        elif r < 0.455:
            op = (CTRL, 0, 0, (rng.getrandbits(n) << 4) | rng.getrandbits(n))
        elif r < 0.48 and (e >= n or not model.eng[e].enabled):
            op = (STEP, e, 0, 0) if rng.random() < 0.5 else (EXEC, e, 0, rand_word(rng, lc_heavy))
        yield op, pins_lo, uio
