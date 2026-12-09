"""Lockstep verification: cham_core RTL (with the IHP SRAM model) vs model/sim.py,
compared every clock cycle: pins, FLAGS, host read data, and per engine PC, X, Y, OSR,
ISR, shift counts, delay, CRC and FIFO levels.

Run:  cd verif && make
      make TESTCASE=test_random_lockstep SEEDS=50 CYCLES=4000
"""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
from asm import assemble                                    # noqa: E402
from sim import (Chip, CFG_FIELDS, N_CFG_REGS, IMEM_DEPTH, WR_IMEM, WR_CFG,  # noqa: E402
                 WR_TXF, RD_RXF, RD_STATUS, CTRL, EXEC, STEP, RD_DBG)

N = int(os.environ.get("N", "3"))
PROG_DIR = os.path.join(HERE, "..", "programs")
READS = (RD_RXF, RD_STATUS, RD_DBG)
DBGW = 256

# dbg port layout (see cham_engine.v)
DBG_FIELDS = [("pc", 0, 9), ("x", 9, 32), ("y", 41, 32), ("osr", 73, 32), ("isr", 105, 32),
              ("osr_cnt", 137, 6), ("isr_cnt", 143, 6), ("delay", 149, 5), ("crc", 154, 32),
              ("crc_on", 186, 1), ("tx_cnt", 187, 3), ("rx_cnt", 190, 3), ("crc_val", 193, 32)]


def model_fields(e):
    return {"pc": e.pc, "x": e.x, "y": e.y, "osr": e.osr, "isr": e.isr,
            "osr_cnt": e.osr_cnt, "isr_cnt": e.isr_cnt, "delay": e.delay, "crc": e.crc,
            "crc_on": int(e.crc_on), "tx_cnt": len(e.txf), "rx_cnt": len(e.rxf),
            "crc_val": e.crc_value()}


def prog(name):
    with open(os.path.join(PROG_DIR, name)) as fh:
        return assemble(fh.read())


class Lockstep:
    def __init__(self, dut):
        self.dut = dut
        self.model = Chip(N)
        self.ncycles = 0
        self.clk_started = False
        self.idle = (0, 0)

    async def reset(self, clear_imem=True):
        d = self.dut
        if not self.clk_started:
            cocotb.start_soon(Clock(d.clk, 10, "ns").start())
            self.clk_started = True
        for sig in (d.h_valid, d.h_cmd, d.h_eng, d.h_addr, d.h_data, d.pin_in_lo, d.uio_in,
                    d.pk_cmd, d.pk_eng, d.pk_addr):
            sig.value = 0
        d.rst_n.value = 0
        for _ in range(3):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst_n.value = 1
        self.model = Chip(N)
        if clear_imem:
            # the SRAM has no reset: give every word a defined value (the model's 0)
            for e in range(N):
                for i in range(IMEM_DEPTH):
                    await self.cycle((WR_IMEM, e, i, 0))

    async def cycle(self, op=None, pins_lo=None, uio=None):
        d = self.dut
        pins_lo = self.idle[0] if pins_lo is None else pins_lo
        uio = self.idle[1] if uio is None else uio
        d.pin_in_lo.value = pins_lo
        d.uio_in.value = uio
        if op is None:
            d.h_valid.value = 0
        else:
            cmd, eng, addr, data = op
            d.h_valid.value, d.h_cmd.value, d.h_eng.value = 1, cmd, eng
            d.h_addr.value, d.h_data.value = addr, data
        await Timer(1, "ns")
        rtl_rd = int(d.h_rdata.value) if op is not None and op[0] in READS else None

        await RisingEdge(d.clk)
        (m_uo, m_uio, m_oe), m_rd = self.model.cycle(pins_lo << 3, uio, op)
        await ReadOnly()
        self.ncycles += 1
        errs = []
        if rtl_rd is not None and rtl_rd != m_rd:
            errs.append(f"host read {op}: rtl={rtl_rd:#x} model={m_rd:#x}")
        got = (int(d.uo_pins.value), int(d.uio_out.value), int(d.uio_oe.value))
        if got != (m_uo, m_uio, m_oe):
            errs.append(f"pins rtl(uo,uio,oe)={[hex(v) for v in got]} "
                        f"model={[hex(v) for v in (m_uo, m_uio, m_oe)]}")
        if int(d.flags.value) != self.model.flags_q:
            errs.append(f"flags rtl={int(d.flags.value):#04x} model={self.model.flags_q:#04x}")
        dbg = int(d.dbg_flat.value)
        for i, e in enumerate(self.model.eng):
            word = (dbg >> (DBGW * i)) & ((1 << DBGW) - 1)
            mf = model_fields(e)
            for name, lsb, w in DBG_FIELDS:
                rv = (word >> lsb) & ((1 << w) - 1)
                if rv != mf[name]:
                    errs.append(f"eng{i}.{name}: rtl={rv:#x} model={mf[name]:#x}")
        if errs:
            raise AssertionError(f"lockstep mismatch at cycle {self.ncycles} (op={op}):\n  "
                                 + "\n  ".join(errs))
        await FallingEdge(d.clk)
        return got, rtl_rd

    async def load(self, eng, p, base=0, **fields):
        for i, w in enumerate(p.words):
            await self.cycle((WR_IMEM, eng, base + i, w))
        fields = dict(wrap_bottom=p.wrap_bottom + base, wrap_top=p.wrap_top + base,
                      side_count=p.side_count, side_pindir=p.side_pindir, **fields)
        regs = list(self.model.eng[eng].regs)
        for name, v in fields.items():
            r, lsb, w = CFG_FIELDS[name]
            regs[r] = (regs[r] & ~(((1 << w) - 1) << lsb)) | ((v & ((1 << w) - 1)) << lsb)
        for r, v in enumerate(regs):
            if v != self.model.eng[eng].regs[r]:
                await self.cycle((WR_CFG, eng, r, v))

    async def ctrl(self, enable_mask, restart_mask=0):
        await self.cycle((CTRL, 0, 0, (restart_mask << 4) | enable_mask))


def uart_decode(samples, period):
    out, i, n = [], 0, len(samples)
    while i < n and samples[i] == 0:
        i += 1
    while True:
        while i < n and samples[i] == 1:
            i += 1
        if i >= n:
            break
        mid = i + period // 2
        if mid + period * 9 >= n:
            break
        assert samples[mid] == 0
        b = sum(samples[mid + period * (k + 1)] << k for k in range(8))
        assert samples[mid + period * 9] == 1, "framing error"
        out.append(b)
        i = mid + period * 9
    return out


# ============================== directed tests ==============================
@cocotb.test()
async def test_uart_tx_v1_program(dut):
    """A v1 program (uart_tx.asm) reassembled for the 32-bit ISA runs unchanged."""
    ls = Lockstep(dut)
    await ls.reset()
    TX, DIV = 5, 4
    await ls.load(0, prog("uart_tx.asm"), clkdiv_int=DIV, out_base=TX, out_count=1,
                  side_base=TX, out_shr=1)
    await ls.ctrl(0b001, 0b001)
    data, pending, samples = [0x55, 0xA3, 0x00, 0xFF, 0x0F], [0x55, 0xA3, 0x00, 0xFF, 0x0F], []
    for _ in range(2500):
        op = None
        if pending and len(ls.model.eng[0].txf) < 4:
            op = (WR_TXF, 0, 0, pending.pop(0))
        (uo, _, _), _ = await ls.cycle(op)
        samples.append(uo & 1)
    assert uart_decode(samples, DIV * 8) == data


LONG_SRC = """
; a program longer than 32 instructions that lives near the top of the 256-word memory:
; counts with 32-bit X/Y, uses 16-bit SET immediates, 32-bit OUT and long delays
    set   x, 40000
    set   y, 3
    mov   osr, ~null
far:
    out   pins, 32      [31]
    jmp   x--, near
    jmp   done
near:
""" + "\n".join("    set   pins, %d [%d]" % (k * 977 & 0xFFFF, k % 32) for k in range(40)) + """
    jmp   y--, far
    set   y, 3
    jmp   far
done:
    irq
    jmp   done
"""


@cocotb.test()
async def test_long_program_high_addresses(dut):
    """A 50-instruction program at address 200..: jumps above 32, wrap, 32-bit counters."""
    ls = Lockstep(dut)
    await ls.reset()
    p = assemble(LONG_SRC)
    assert len(p.words) > 32
    base = 200
    # jump targets are absolute: relocate by rewriting the JMP address field
    words = [(w + base) if (w >> 29) == 0 else w for w in p.words]
    for i, w in enumerate(words):
        await ls.cycle((WR_IMEM, 0, base + i, w))
    await ls.cycle((WR_CFG, 0, 1, (5 << 15) | (16 << 20) | 5 | (20 << 5)))  # set/out pins uo0..
    await ls.cycle((WR_CFG, 0, 3, (base + len(words) - 1) << 9 | base))
    await ls.cycle((EXEC, 0, 0, 0 << 29 | base))                           # jmp base
    await ls.ctrl(0b001)
    for _ in range(4000):
        await ls.cycle()
    assert ls.model.eng[0].pc >= base


@cocotb.test()
async def test_imem_host_write_rules(dut):
    """Host writes while enabled are ignored; a write to the current PC while disabled
    is seen by the next STEP (SRAM write-through); EXEC jumps then STEP."""
    ls = Lockstep(dut)
    await ls.reset()
    a = assemble("set pins, 1\nset pins, 2\nset pins, 3\njmp 0")
    await ls.load(0, a, set_base=5, set_count=2)
    await ls.ctrl(0b001, 0b001)
    for i in range(40):
        await ls.cycle((WR_IMEM, 0, i % 4, 0xFFFFFFFF) if i % 3 == 0 else None)
    await ls.ctrl(0b000)
    pc = ls.model.eng[0].pc
    await ls.cycle((WR_IMEM, 0, pc, assemble("set pins, 0").words[0]))
    await ls.cycle((STEP, 0, 0, 0))
    pc = ls.model.eng[0].pc
    await ls.cycle((WR_IMEM, 0, (pc + 7) % IMEM_DEPTH, 0xFFFFFFFF))   # not the PC: output keeps imem[pc]
    await ls.cycle((STEP, 0, 0, 0))
    await ls.cycle((WR_IMEM, 0, 100, assemble("set pins, 3").words[0]))
    await ls.cycle((EXEC, 0, 0, assemble("jmp 100").words[0]))
    await ls.cycle((STEP, 0, 0, 0))
    await ls.cycle((STEP, 0, 0, 0))
    for _ in range(5):
        await ls.cycle()


@cocotb.test()
async def test_crc32_ethernet(dut):
    """CRC-32 (IEEE 802.3) of '123456789' computed by the engine: check value 0xCBF43926."""
    ls = Lockstep(dut)
    await ls.reset()
    p = assemble("crc reset\ncrc on\n.wrap_target\nout null, 8\n.wrap")
    await ls.load(0, p, out_shr=1, autopull=1, pull_thresh=8, crc_poly=0x04C11DB7,
                  crc_init=0xFFFFFFFF, crc_width=32)
    await ls.ctrl(0b001, 0b001)
    todo = list(b"123456789")
    for _ in range(200):
        op = None
        if todo and len(ls.model.eng[0].txf) < 4:
            op = (WR_TXF, 0, 0, todo.pop(0))
        await ls.cycle(op)
    _, crc = await ls.cycle((RD_DBG, 0, 5, 0))
    rev = int(f"{crc:032b}"[::-1], 2) ^ 0xFFFFFFFF
    assert rev == 0xCBF43926, hex(rev)


JMP_SRC = """
; every way X / Y change, each followed at once by every JMP condition that reads them
    set   x, 5
    set   y, 5
    jmp   x!=y, bad
    set   y, 6
    jmp   x!=y, ok1
    jmp   bad
ok1:
    mov   x, y
    jmp   x!=y, bad
    mov   y, null
    jmp   !y, ok2
    jmp   bad
ok2:
    jmp   y--, bad
    jmp   !y, bad
    set   y, 7
    mov   osr, ~null
    out   x, 32
    jmp   !x, bad
    jmp   x!=y, ok3
    jmp   bad
ok3:
    pull  block
    out   y, 32
    jmp   x!=y, ok4
    jmp   bad
ok4:
    set   x, 1
    jmp   x--, ok5
    jmp   bad
ok5:
    jmp   !x, ok6
    jmp   bad
ok6:
    in    y, 32
    mov   x, isr
    jmp   x!=y, bad
    set   x, 0
    jmp   x--, bad
    jmp   !x, bad
    jmp   x!=y, ok7
    jmp   bad
ok7:
    irq
    jmp   ok7
bad:
    flag  set 7
    jmp   bad
"""


@cocotb.test()
async def test_jump_conditions(dut):
    """X / Y change by SET, MOV, OUT, IN, x--, y--, followed at once by each JMP condition
    (the RTL keeps x==0, y==0, x!=y precomputed in flip-flops)."""
    ls = Lockstep(dut)
    await ls.reset()
    await ls.load(0, assemble(JMP_SRC))
    await ls.ctrl(0b001, 0b001)
    await ls.cycle((WR_TXF, 0, 0, 0x12345678))
    for _ in range(60):
        await ls.cycle()
    e = ls.model.eng[0]
    assert e.irq and not (ls.model.flags_q >> 7) & 1, "program took a wrong branch"


@cocotb.test()
async def test_rx_pop_timing(dut):
    """Engine pushes every cycle into a full RX FIFO while the host reads it: a host read
    frees its slot only from the next cycle (no same-cycle credit)."""
    ls = Lockstep(dut)
    await ls.reset()
    await ls.load(1, assemble("set x, 0\n.wrap_target\nmov isr, x\npush block\njmp x--, 2\n.wrap"))
    await ls.ctrl(0b010, 0b010)
    for _ in range(20):
        await ls.cycle()
    for k in range(24):
        await ls.cycle((RD_RXF, 1, 0, 0) if k % 3 != 2 else None)
    for _ in range(10):
        await ls.cycle()


FETCH_SRC = """
    set   x, 0
    jmp   a
    flag  set 7
a:  jmp   !x, c
    flag  set 7
c:  jmp   c2
    flag  set 7
c2: set   y, 1
    jmp   x--, bad
d:  jmp   d
bad:
    flag  set 7
    jmp   bad
"""


@cocotb.test()
async def test_fetch_pipeline(dut):
    """Instruction register + one-ahead SRAM read, checked against fixed expectations
    (not only the model): at divider 1 and delay 0 an unconditional JMP, a not-taken
    conditional JMP and a jump-to-self cost nothing (also an unconditional JMP reached by a
    redirect); a taken conditional JMP and a restart cost one clock. Then an issue that falls due while the pipeline refills is kept
    (STEP right after IMEM writes, and a fractional divider of 1.5)."""
    ls = Lockstep(dut)
    await ls.reset()
    await ls.load(0, assemble(FETCH_SRC))
    await ls.ctrl(0b001, 0b001)
    pcs = []
    for _ in range(9):
        await ls.cycle()
        pcs.append(ls.model.eng[0].pc)
    assert pcs == [0, 1, 3, 5, 5, 7, 8, 9, 9], f"fetch timing: pc trace {pcs}"
    assert not (ls.model.flags_q >> 7) & 1

    # STEP while the pipeline is empty after IMEM writes: the step waits, it is not lost
    await ls.ctrl(0b000)
    for k in range(3):
        await ls.cycle((WR_IMEM, 0, 20 + k, assemble(f"set x, {k + 5}").words[0]))
        await ls.cycle((STEP, 0, 0, 0))
        for _ in range(3):
            await ls.cycle()

    # EXEC is loaded into the IR and the program instruction restored after it:
    # back-to-back EXECs, EXEC then STEP, EXEC during a refill, EXEC that jumps
    await ls.ctrl(0b000)
    w = lambda src: assemble(src).words[0]
    await ls.cycle((EXEC, 0, 0, w("set y, 11")))
    await ls.cycle((EXEC, 0, 0, w("set y, 12")))
    await ls.cycle((STEP, 0, 0, 0))
    await ls.cycle((EXEC, 0, 0, w("mov x, y")))
    await ls.cycle((STEP, 0, 0, 0))
    await ls.cycle((EXEC, 0, 0, w("jmp 30")))               # PC = 30 (old word: jmp 0)
    for _ in range(3):
        await ls.cycle()
    await ls.cycle((WR_IMEM, 0, 30, w("set y, 3")))          # rewrite the word at the PC
    await ls.cycle()                                         # EMPTY -> LOAD
    await ls.cycle((EXEC, 0, 0, w("set x, 7")))              # EXEC arrives during LOAD
    await ls.cycle((STEP, 0, 0, 0))                          # must run the new word
    await ls.cycle()
    assert ls.model.eng[0].y == 3 and ls.model.eng[0].x == 7
    await ls.cycle((EXEC, 0, 0, w("jmp 20")))
    await ls.cycle((EXEC, 0, 0, w("set y, 9")))
    for _ in range(2):
        await ls.cycle((STEP, 0, 0, 0))
        await ls.cycle()

    # WRAP rewritten while the engine runs at divider 1: the prefetched word was read for
    # the old wrap point, so it must not be used (prediction re-checked against the PC)
    await ls.load(2, assemble("set x, 1\nset y, 2\nmov isr, x\nset x, 3\nset y, 4\n"
                              "mov isr, y\nset x, 5"), clkdiv_int=1)
    await ls.ctrl(0b100, 0b100)
    for k in range(60):
        top, bot = [(2, 0), (6, 1), (3, 3), (5, 2)][k % 4]
        await ls.cycle((WR_CFG, 2, 3, (top << 9) | bot) if k % 3 == 0 else None)
    await ls.ctrl(0b000)

    # fractional divider 1.5 with taken conditional jumps: ticks land in LOAD clocks
    await ls.load(1, assemble(".wrap_target\nset x, 1\nl: jmp x--, l\nset pins, 1\n"
                              "jmp !y, m\nm: set pins, 0\n.wrap"),
                  clkdiv_int=1, clkdiv_frac=128, set_count=1)
    await ls.ctrl(0b010, 0b010)
    for _ in range(80):
        await ls.cycle()


@cocotb.test()
async def test_three_protocols_lockstep(dut):
    """Three v1 programs at once against reference devices, compared every clock:
    I2C controller (engine 0) writing to an I2C target with clock stretching, UART RX
    (engine 1) from a waveform, SPI mode 0 loopback (engine 2). Host traffic is one
    transaction per clock (TX writes and RX reads interleaved)."""
    from protocols import I2CTarget, i2c_wired_and, i2c_word, uart_wave
    ls = Lockstep(dut)
    await ls.reset()
    await ls.load(0, prog("i2c_controller.asm"), clkdiv_int=2, set_base=12, set_count=2,
                  out_base=12, out_count=1, in_base=12, side_base=13)
    await ls.load(1, prog("uart_rx.asm"), clkdiv_int=4, in_base=0, jmp_pin=0, in_shr=1)
    await ls.load(2, prog("spi_mode0.asm"), clkdiv_int=3, side_base=6, out_base=7,
                  out_count=1, in_base=1, autopull=1, autopush=1, pull_thresh=8,
                  push_thresh=8)
    await ls.ctrl(0b111, 0b111)
    tgt = I2CTarget(addr=0x50, stretch=10)
    i2c_tx = [i2c_word(0xA0, start=True), i2c_word(0x10), i2c_word(0xAB),
              i2c_word(0xCD, stop=True)]
    spi_tx = [0xA5, 0x3C, 0x81]
    todo = {0: [w << 16 for w in i2c_tx], 2: [b << 24 for b in spi_tx]}   # MSB first: top
    wave = uart_wave([0x4B, 0x00, 0xFF], 32)
    rx = {0: [], 1: [], 2: []}
    for cyc in range(9000):
        m = ls.model
        uo, uio_out, uio_oe = m.outputs()
        sda, scl, uio_in = i2c_wired_and(uio_out, uio_oe, tgt)
        tgt.step(sda, scl)
        pins_lo = (wave[cyc] if cyc < len(wave) else 1) | (((uo >> 2) & 1) << 1)
        op = None
        for e in (0, 1, 2):
            if m.eng[e].rxf:
                op = (RD_RXF, e, 0, 0)
                break
        else:
            for e, q in todo.items():
                if q and len(m.eng[e].txf) < 4:
                    op = (WR_TXF, e, 0, q.pop(0))
                    break
        _, rd = await ls.cycle(op, pins_lo=pins_lo, uio=uio_in)
        if op is not None and op[0] == RD_RXF:
            rx[op[1]].append(rd)
    assert tgt.mem[0x10:0x12] == bytes([0xAB, 0xCD]), tgt.mem[0x10:0x12]
    assert [w & 1 for w in rx[0]] == [0, 0, 0, 0], rx[0]                 # all ACKed
    assert [(w >> 16) & 0xFF for w in rx[1]] == [0x4B, 0x00, 0xFF], [hex(w) for w in rx[1]]
    assert [w & 0xFF for w in rx[2]] == spi_tx, [hex(w) for w in rx[2]]


@cocotb.test()
async def test_new_protocols_lockstep(dut):
    """Chameleon-only programs, RTL vs model every clock: USB full-speed TX on engine 0 at
    CLKDIV 1 (taken jumps with delay, 4 ticks per bit) and the CRC-32 framed TX on engine 2
    at CLKDIV 1, checked with independent decoders and zlib.crc32."""
    import zlib
    from protocols import (usb_packet, usb_ls_decode, usb_fs_words, usb_stuffed_bits,
                           crc32_frame_words, clocked_frames)
    ls = Lockstep(dut)
    await ls.reset()
    await ls.load(0, prog("usb_fs_tx.asm"), clkdiv_int=1, out_base=5, set_base=5,
                  set_count=2, out_shr=1, autopull=1, pull_thresh=0, linecode=2, stuff_n=6,
                  lc_diff=1)
    await ls.load(2, prog("crc32_frame_tx.asm"), clkdiv_int=1, out_base=9, out_count=1,
                  side_base=10, set_base=11, set_count=1, out_shr=1, autopull=1,
                  pull_thresh=0, crc_poly=0x04C11DB7, crc_init=0xFFFFFFFF, crc_width=0)
    await ls.ctrl(0b101, 0b101)
    usb = [usb_packet(0x3, [0xFF, 0xFF, 0x7E, 0x01]), usb_packet(0x2)]
    usb_q = [(0, usb_fs_words(usb[0])), (4 * (usb_stuffed_bits(usb[0]) + 3) + 30,
                                         usb_fs_words(usb[1]))]
    pay = [list(b"Chameleon"), [0xA5] * 5]
    crc_q = [(0, crc32_frame_words(pay[0])), (4 * (8 * 9 + 40) + 30, crc32_frame_words(pay[1]))]
    todo = {0: [], 2: []}
    levels = []
    for cyc in range(1500):
        for e, q in ((0, usb_q), (2, crc_q)):
            if q and q[0][0] <= cyc:
                todo[e] += q.pop(0)[1]
        op = None
        for e in (0, 2):
            if todo[e] and len(ls.model.eng[e].txf) < 4:
                op = (WR_TXF, e, 0, todo[e].pop(0))
                break
        await ls.cycle(op)
        levels.append(ls.model.outputs()[0])
    got = usb_ls_decode([(v & 1, (v >> 1) & 1) for v in levels[2:]], cpb=4)
    assert [p for p, _ in got] == [p[1:] for p in usb], got
    frames = clocked_frames(levels, data_bit=4, clk_bit=5, frame_bit=6)
    assert [f[:-4] for f in frames] == pay, frames
    assert all(bytes(f[-4:]) == zlib.crc32(bytes(p)).to_bytes(4, "little")
               for p, f in zip(pay, frames)), frames


# ============================== random ==============================
@cocotb.test()
async def test_batch2_protocols_lockstep(dut):
    """Protocol batch 2 in RTL lockstep, three engines at once: MIL-STD-1553 (back-to-back
    words, divider 2), S/PDIF (biphase mark, divider 2) and the SD card command line with
    the card model on a bidirectional uio pin (CRC-7 checked both ways)."""
    import protocols as P
    ls = Lockstep(dut)
    await ls.reset()
    await ls.load(0, prog("mil1553_tx.asm"), clkdiv_int=2, out_base=5, set_base=5,
                  set_count=2, linecode=3, lc_diff=1, out_shr=1, autopull=1, pull_thresh=0)
    await ls.load(1, prog("spdif_tx.asm"), clkdiv_int=2, out_base=7, out_count=1, out_shr=1,
                  autopull=1, pull_thresh=0)
    await ls.load(2, prog("sd_cmd.asm"), clkdiv_int=2, side_base=8, out_base=12,
                  out_count=1, set_base=12, set_count=1, in_base=12, jmp_pin=12, out_shr=0,
                  in_shr=0, crc_poly=0x09, crc_width=7, crc_init=0)
    await ls.ctrl(0b111, 0b111)
    msg = [("C", 0x2862), ("D", 0xBEEF), ("D", 0x1234)]
    frames = [((k * 0x1357) & 0xFFFFF, (k * 0x2468) & 0xFFFFF) for k in range(5)]
    todo = {0: P.mil1553_stream(msg), 1: P.spdif_stream(frames),
            2: [(0x48 << 24) | (1 << 23), 0x1AA, (0x77 << 24) | (1 << 23), 0]}
    card = P.SdCard()
    line, levels, rx = 1, [], []
    for cyc in range(5200):
        uo, uio_out, uio_oe = ls.model.outputs()
        d = card.step((uo >> 3) & 1, line)
        line = (uio_out & 1) if uio_oe & 1 else (1 if d is None else d)
        op = None
        if ls.model.eng[2].rxf:
            op = (RD_RXF, 2, 0, 0)
        else:
            for e in (1, 0, 2):
                if todo[e] and len(ls.model.eng[e].txf) < 4:
                    op = (WR_TXF, e, 0, todo[e].pop(0))
                    break
        _, rd = await ls.cycle(op, uio=line)
        if op is not None and op[0] == RD_RXF:
            rx.append(rd)
        levels.append(uo)
    got = P.mil1553_decode([(v >> 1) & 1 for v in levels], [v & 1 for v in levels], 16)
    assert [(s_, d_) for s_, d_, _, _ in got] == msg, got
    sp = P.spdif_decode([(v >> 2) & 1 for v in levels], 8)
    assert [x[2] for x in sp[:10]] == [v for f in frames for v in f], sp[:3]
    assert card.cmds == [(8, 0x1AA), (55, 0)], card.cmds
    assert len(rx) == 8 and rx[1] == 0x1AA and rx[3] == rx[2] >> 1 and rx[7] == rx[6] >> 1, rx


from stimulus import rand_word, setup_ops, run_ops                # noqa: E402


@cocotb.test()
async def test_random_lockstep(dut):
    """Random programs over all 256 words + random config + random pins + random host
    traffic on all engines; RTL and model must agree on every cycle."""
    seeds = int(os.environ.get("SEEDS", "6"))
    cycles = int(os.environ.get("CYCLES", "3000"))
    ls = Lockstep(dut)
    for seed in range(seeds):
        rng = random.Random(seed)
        await ls.reset(clear_imem=False)
        lc_heavy = seed % 2 == 1
        for op in setup_ops(rng, lc_heavy, N):
            await ls.cycle(op)
        await ls.ctrl(rng.getrandbits(N), (1 << N) - 1)
        for op, pins_lo, uio in run_ops(rng, lc_heavy, N, ls.model, cycles):
            await ls.cycle(op, pins_lo, uio)
        dut._log.info(f"seed {seed}: {cycles} cycles ok")
    dut._log.info(f"random lockstep: {seeds} seeds, {ls.ncycles} cycles total, 0 mismatches")
