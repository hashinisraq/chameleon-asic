"""Assembler for the Chameleon ISA (docs/spec.md): 32-bit instructions, 256 words per engine.

Syntax (case-insensitive, ';' starts a comment):
    .side_set <n> [opt] [pindirs]     n = 0..3
    .wrap_target / .wrap
    label:
    <instr> [args] [side <v>] [<delay>]

Usage:
    from asm import assemble
    prog = assemble(open("uart_tx.asm").read())
    prog.words  -> list of 32-bit instruction words

Encoding: [31:29] op, [28:24] delay, [23] side enable, [22:20] side value, [19:0] args.
"""
import re
from dataclasses import dataclass, field

OP_JMP, OP_WAIT, OP_IN, OP_OUT, OP_PUSHPULL, OP_MOV, OP_SET, OP_SYS = range(8)

JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!osre": 7}
WAIT_SRC = {"pin": 0, "gpio": 1, "flag": 2}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "isr": 4, "osr": 5, "crc": 6}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 3, "crc": 4, "pc": 5, "isr": 6, "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 4, "isr": 5, "osr": 6, "crc": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}
SYS_SUB = {("flag", "set"): 0, ("flag", "clr"): 1, ("crc", "reset"): 2,
           ("crc", "on"): 3, ("crc", "off"): 4, ("irq",): 5, ("lc", "reset"): 6}

IMEM_DEPTH = 256


class AsmError(Exception):
    pass


@dataclass
class Program:
    words: list
    wrap_bottom: int
    wrap_top: int
    side_count: int = 0
    side_opt: int = 0
    side_pindir: int = 0
    labels: dict = field(default_factory=dict)


def _lookup(table, key, what, ln):
    if key not in table:
        raise AsmError(f"line {ln}: unknown {what} '{key}' (valid: {', '.join(k for k in table if k)})")
    return table[key]


def _num(tok, ln, labels=None):
    tok = tok.strip()
    if labels is not None and tok in labels:
        return labels[tok]
    try:
        return int(tok, 0)
    except ValueError:
        raise AsmError(f"line {ln}: bad number or unknown label '{tok}'")


def _range(v, lo, hi, what, ln):
    if not lo <= v <= hi:
        raise AsmError(f"line {ln}: {what} {v} out of range {lo}..{hi}")
    return v


def _encode_sd(delay, side, sc, sopt, ln):
    """Bits [28:20]: delay (0..31), side enable, side value."""
    _range(delay, 0, 31, "delay", ln)
    if side is not None and sc == 0:
        raise AsmError(f"line {ln}: 'side' used but .side_set is 0")
    if sc and not sopt and side is None:
        raise AsmError(f"line {ln}: side-set is mandatory (use '.side_set {sc} opt' to make it optional)")
    sd = delay << 4
    if sc and side is not None:
        _range(side, 0, (1 << sc) - 1, "side value", ln)
        sd |= 8 | side
    return sd


def _encode_body(text, labels, ln):
    toks = text.replace(",", " ").split()
    mn, a = toks[0], toks[1:]

    if mn == "nop":                                   # mov y, y
        return OP_MOV, (MOV_DST["y"] << 16) | (MOV_SRC["y"] << 10)

    if mn == "jmp":
        if len(a) == 1:
            cond, tgt = "", a[0]
        elif len(a) == 2:
            cond, tgt = a
        else:
            raise AsmError(f"line {ln}: jmp [cond,] target")
        c = _lookup(JMP_COND, cond, "jmp condition", ln)
        addr = _range(_num(tgt, ln, labels), 0, IMEM_DEPTH - 1, "jmp target", ln)
        return OP_JMP, (c << 16) | addr

    if mn == "wait":
        if len(a) != 3:
            raise AsmError(f"line {ln}: wait <pol> <pin|gpio|flag> <n>")
        pol = _range(_num(a[0], ln), 0, 1, "wait polarity", ln)
        src = _lookup(WAIT_SRC, a[1], "wait source", ln)
        idx = _range(_num(a[2], ln), 0, 7 if src == 2 else 31, "wait index", ln)
        return OP_WAIT, (pol << 19) | (src << 17) | idx

    if mn in ("in", "out"):
        if len(a) != 2:
            raise AsmError(f"line {ln}: {mn} <operand>, <count>")
        tbl = IN_SRC if mn == "in" else OUT_DST
        s = _lookup(tbl, a[0], f"{mn} operand", ln)
        n = _range(_num(a[1], ln), 1, 32, "bit count", ln) & 31     # 32 encodes as 0
        return (OP_IN if mn == "in" else OP_OUT), (s << 16) | n

    if mn in ("push", "pull"):
        flag_kw = "iffull" if mn == "push" else "ifempty"
        for t in a:
            if t not in (flag_kw, "block", "noblock"):
                raise AsmError(f"line {ln}: bad {mn} option '{t}'")
        d = 1 if mn == "pull" else 0
        iff = 1 if flag_kw in a else 0
        blk = 0 if "noblock" in a else 1
        return OP_PUSHPULL, (d << 19) | (iff << 18) | (blk << 17)

    if mn == "mov":
        if len(a) != 2:
            raise AsmError(f"line {ln}: mov <dst>, [~|::]<src>")
        dst = _lookup(MOV_DST, a[0], "mov destination", ln)
        s, op = a[1], 0
        if s.startswith("::"):
            op, s = 2, s[2:]
        elif s[0] in "~!":
            op, s = 1, s[1:]
        src = _lookup(MOV_SRC, s, "mov source", ln)
        return OP_MOV, (dst << 16) | (op << 14) | (src << 10)

    if mn == "set":
        if len(a) != 2:
            raise AsmError(f"line {ln}: set <dst>, <0..65535>")
        dst = _lookup(SET_DST, a[0], "set destination", ln)
        v = _range(_num(a[1], ln), 0, 0xFFFF, "set value", ln)
        return OP_SET, (dst << 16) | v

    if mn in ("flag", "crc", "irq", "lc"):
        key = tuple(toks[:2]) if mn in ("flag", "crc", "lc") else ("irq",)
        if key not in SYS_SUB:
            raise AsmError(f"line {ln}: bad system instruction '{text}'")
        idx = 0
        if mn == "flag":
            if len(toks) != 3:
                raise AsmError(f"line {ln}: flag set|clr <0..7>")
            idx = _range(_num(toks[2], ln), 0, 7, "flag index", ln)
        if mn == "lc":                       # lc reset [line level 0|1]
            if len(toks) > 3:
                raise AsmError(f"line {ln}: lc reset [0|1]")
            idx = _range(_num(toks[2], ln), 0, 1, "line level", ln) if len(toks) == 3 else 0
        return OP_SYS, (SYS_SUB[key] << 16) | idx

    raise AsmError(f"line {ln}: unknown instruction '{mn}'")


def assemble(src):
    side_count, side_opt, side_pindir = 0, 0, 0
    labels, insts = {}, []
    wrap_bottom, wrap_top = None, None

    for ln, raw in enumerate(src.splitlines(), 1):
        line = raw.split(";")[0].strip().lower()
        while True:
            m = re.match(r"^([a-z_]\w*):\s*(.*)$", line)
            if not m:
                break
            if m.group(1) in labels:
                raise AsmError(f"line {ln}: duplicate label '{m.group(1)}'")
            labels[m.group(1)] = len(insts)
            line = m.group(2).strip()
        if not line:
            continue
        if line.startswith(".side_set"):
            p = line.split()
            side_count = _range(_num(p[1], ln), 0, 3, "side_set count", ln)
            side_opt = 1 if "opt" in p[2:] else 0
            side_pindir = 1 if "pindirs" in p[2:] else 0
            continue
        if line == ".wrap_target":
            wrap_bottom = len(insts)
            continue
        if line == ".wrap":
            wrap_top = len(insts) - 1
            continue
        if line.startswith("."):
            raise AsmError(f"line {ln}: unknown directive '{line}'")
        insts.append((ln, line))

    if not insts:
        raise AsmError("empty program")
    if len(insts) > IMEM_DEPTH:
        raise AsmError(f"program has {len(insts)} instructions, max {IMEM_DEPTH}")

    words = []
    for ln, text in insts:
        delay, side = 0, None
        m = re.search(r"\[\s*(\w+)\s*\]\s*$", text)
        if m:
            delay, text = _num(m.group(1), ln), text[:m.start()].strip()
        m = re.search(r"\bside\s+(\w+)\s*$", text)
        if m:
            side, text = _num(m.group(1), ln), text[:m.start()].strip()
        sd = _encode_sd(delay, side, side_count, side_opt, ln)
        op, args = _encode_body(text, labels, ln)
        words.append((op << 29) | (sd << 20) | args)

    return Program(words,
                   wrap_bottom if wrap_bottom is not None else 0,
                   wrap_top if wrap_top is not None else len(words) - 1,
                   side_count, side_opt, side_pindir, labels)


if __name__ == "__main__":
    import sys
    p = assemble(open(sys.argv[1]).read())
    for i, w in enumerate(p.words):
        print(f"{i:03d}: {w:08x}")
    print(f"wrap {p.wrap_bottom}..{p.wrap_top}  side_set {p.side_count} opt={p.side_opt}")
