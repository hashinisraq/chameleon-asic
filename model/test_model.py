"""Self-tests for the Chameleon assembler and golden model.   python3 model/test_model.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from asm import assemble, AsmError  # noqa: E402
from sim import Chip, RD_DBG, RD_RXF, WR_TXF  # noqa: E402

PROG = os.path.join(HERE, "..", "programs")


def test_encoding():
    w = assemble(".side_set 1\npull block side 1 [7]").words[0]
    assert w == (4 << 29) | (7 << 24) | (1 << 23) | (1 << 20) | (1 << 19) | (1 << 17), hex(w)
    assert assemble("jmp x--, 200\n" + "nop\n" * 200).words[0] == (2 << 16) | 200
    assert assemble("set x, 65535").words[0] == (6 << 29) | (1 << 16) | 0xFFFF
    assert assemble("in pins, 32").words[0] == (2 << 29)          # 32 encodes as 0
    for bad in ("set x, 65536", "in pins, 33", "nop [32]", "jmp 256"):
        try:
            assemble(bad + ("\nnop" * 200 if "jmp" in bad else ""))
            raise AssertionError("accepted: " + bad)
        except AsmError:
            pass


def test_all_v1_programs_assemble():
    for f in sorted(os.listdir(PROG)):
        if f.endswith(".asm"):
            assemble(open(os.path.join(PROG, f)).read())


def test_uart_tx():
    chip = Chip(3)
    chip.load(0, assemble(open(os.path.join(PROG, "uart_tx.asm")).read()),
              clkdiv_int=2, out_base=5, out_count=1, side_base=5, out_shr=1)
    chip.enable(1, 1)
    todo, s = [0x41, 0x5A], []
    for _ in range(600):
        if todo and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, todo.pop(0))
        s.append(chip.step()[0] & 1)
    i = s.index(0, s.index(1))                                 # first start bit after idle
    byte = sum(s[i + 8 + 16 * (k + 1)] << k for k in range(8))
    assert byte == 0x41, hex(byte)


def test_crc32_and_wide_shift():
    chip = Chip(3)
    chip.load(0, assemble("crc reset\ncrc on\n.wrap_target\nout null, 8\n.wrap"),
              out_shr=1, autopull=1, pull_thresh=8, crc_poly=0x04C11DB7,
              crc_init=0xFFFFFFFF, crc_width=32)
    chip.enable(1, 1)
    todo = list(b"123456789")
    for _ in range(100):
        if todo and len(chip.eng[0].txf) < 4:
            chip.host(WR_TXF, 0, 0, todo.pop(0))
        chip.step()
    crc = chip.host(RD_DBG, 0, 5)
    assert int(f"{crc:032b}"[::-1], 2) ^ 0xFFFFFFFF == 0xCBF43926
    # 32-bit in / push round trip
    chip = Chip(3)
    chip.load(1, assemble("pull block\nmov isr, osr\npush block\nout x, 32\nin x, 32\npush block"))
    chip.enable(2, 2)
    chip.host(WR_TXF, 1, 0, 0xDEADBEEF)
    for _ in range(10):
        chip.step()
    assert chip.host(RD_RXF, 1) == 0xDEADBEEF and chip.host(RD_RXF, 1) == 0xDEADBEEF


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
