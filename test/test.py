# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Full-chip tests of Chameleon through the real host SPI port (bursts).

They run on RTL (make) and on the gate-level netlist in the Tiny Tapeout gds workflow
(make GATES=yes), with IHP's SRAM model, so they are kept short.
"""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
sys.path.insert(0, os.path.join(HERE, "..", "host"))
from asm import assemble          # noqa: E402
from sim import CFG_FIELDS, N_CFG_REGS  # noqa: E402

NOP, WR_IMEM, WR_CFG, WR_TXF, RD_RXF, RD_STATUS, CTRL, EXEC, STEP, RD_DBG = range(10)
PROG_DIR = os.path.join(HERE, "..", "programs")


def prog(name):
    with open(os.path.join(PROG_DIR, name)) as fh:
        return assemble(fh.read())


def cfg_regs(p, **fields):
    regs = [0] * N_CFG_REGS
    allf = dict(clkdiv_int=1, wrap_bottom=p.wrap_bottom, wrap_top=p.wrap_top,
                side_count=p.side_count, side_pindir=p.side_pindir)
    allf.update(fields)
    for name, v in allf.items():
        r, lsb, w = CFG_FIELDS[name]
        regs[r] |= (v & ((1 << w) - 1)) << lsb
    return regs


class Host:
    """Bit-banged SPI host (mode 0). half = clk cycles per SCK half period (spec: >= 4)."""

    def __init__(self, dut, half=4):
        self.dut, self.half = dut, half
        self.sck = self.mosi = 0
        self.cs_n = 1
        self.pins_lo = 0
        self.loopback = None          # (uo bit, engine pin 0..4) copied every cycle

    def _apply(self):
        self.dut.ui_in.value = (self.pins_lo << 3) | (self.mosi << 2) | (self.cs_n << 1) | self.sck

    async def start(self):
        d = self.dut
        cocotb.start_soon(Clock(d.clk, 16, "ns").start())    # 62.5 MHz
        d.ena.value = 1
        d.uio_in.value = 0
        self._apply()
        d.rst_n.value = 0
        await ClockCycles(d.clk, 10)
        d.rst_n.value = 1
        await ClockCycles(d.clk, 5)
        cocotb.start_soon(self._loopback_task())

    async def _loopback_task(self):
        while True:
            await FallingEdge(self.dut.clk)
            if self.loopback is not None:
                uo_bit, pin = self.loopback
                b = (int(self.dut.uo_out.value) >> uo_bit) & 1
                self.pins_lo = (self.pins_lo & ~(1 << pin)) | (b << pin)
                self._apply()

    async def _bits(self, value, n):
        """Shift n bits out (MSB first), return the n bits read on MISO."""
        clk, rx = self.dut.clk, 0
        for i in range(n - 1, -1, -1):
            self.sck, self.mosi = 0, (value >> i) & 1
            self._apply()
            await ClockCycles(clk, self.half)
            rx = (rx << 1) | ((int(self.dut.uo_out.value) >> 7) & 1)    # sample at rising edge
            self.sck = 1
            self._apply()
            await ClockCycles(clk, self.half)
        return rx

    async def burst(self, cmd, eng=0, addr=0, words=(), cut_bits=None):
        """One frame: header + data words. Returns (status, [read words]).
        cut_bits: raise CS_N after this many bits of the last word (aborted word)."""
        clk = self.dut.clk
        self.cs_n = 0
        self._apply()
        await ClockCycles(clk, 6)
        status = await self._bits((cmd << 12) | (eng << 9) | (addr & 0x1FF), 16)
        out = []
        for k, w in enumerate(words):
            if cut_bits is not None and k == len(words) - 1:
                await self._bits(w >> (32 - cut_bits), cut_bits)
                break
            out.append(await self._bits(w & 0xFFFFFFFF, 32))
        self.sck = 0
        self._apply()
        await ClockCycles(clk, 2)
        self.cs_n = 1
        self._apply()
        await ClockCycles(clk, 6)
        return status, out

    async def raw(self, tx):
        """One frame from raw bytes (as the host driver builds them); returns the bytes read."""
        clk = self.dut.clk
        self.cs_n = 0
        self._apply()
        await ClockCycles(clk, 6)
        rx = bytearray()
        for b in tx:
            rx.append(await self._bits(b, 8))
        self.sck = 0
        self._apply()
        await ClockCycles(clk, 2)
        self.cs_n = 1
        self._apply()
        await ClockCycles(clk, 6)
        return bytes(rx)

    async def status(self):
        return (await self.burst(NOP))[0]

    async def read(self, cmd, eng=0, addr=0, n=1):
        return (await self.burst(cmd, eng, addr, [0] * n))[1]

    async def load(self, eng, p, **fields):
        await self.burst(WR_IMEM, eng, 0, p.words)
        await self.burst(WR_CFG, eng, 0, cfg_regs(p, **fields))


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


@cocotb.test()
async def test_debug_burst(dut):
    """Header status after reset, then all 8 debug registers of engine 1 in one burst."""
    h = Host(dut)
    await h.start()
    assert await h.status() == 0
    await h.load(1, assemble("set x, 4660\nset y, 22136\njmp 2"))
    await h.burst(CTRL, 0, 0, [(0b010 << 4) | 0b010])
    await ClockCycles(dut.clk, 20)
    pc, x, y, osr, isr, crc, flags, counts = await h.read(RD_DBG, 1, 0, 8)
    assert (pc, x, y) == (2, 4660, 22136), (pc, x, y)
    assert counts == (1 << 9), hex(counts)                     # enabled, FIFOs empty


@cocotb.test()
async def test_fifo_bursts(dut):
    """Echo program: a 4-word TX burst comes back as a 4-word RX burst. Reading past the
    end gives 0 and pops nothing; a word cut short by CS_N pops nothing."""
    h = Host(dut)
    await h.start()
    echo = assemble("pull block\nmov isr, osr\npush block")
    await h.load(2, echo)
    await h.burst(CTRL, 0, 0, [(0b100 << 4) | 0b100])
    data = [0xDEADBEEF, 0x01234567, 0x89ABCDEF, 0xCAFEF00D]
    await h.burst(WR_TXF, 2, 0, data)
    await ClockCycles(dut.clk, 40)
    st = await h.status()
    assert (st >> 6) & 1, hex(st)                              # engine 2 RX not empty
    await h.burst(RD_RXF, 2, 0, [0], cut_bits=12)              # aborted word: no pop
    got = await h.read(RD_RXF, 2, 0, 6)
    assert got == data + [0, 0], [hex(v) for v in got]
    assert (await h.status() >> 6) & 1 == 0


@cocotb.test()
async def test_rx_read_while_words_arrive(dut):
    """Long RD_RXF bursts while the engine pushes a word about every 1000 clocks, so most
    read words start on an empty FIFO and words arrive at every phase of a read word. A read word that started on an empty FIFO
    returns 0 and must not pop the word that arrives during it, so every pushed value is
    read exactly once, in order."""
    h = Host(dut)
    await h.start()
    n = 24
    src = f"set x, {n}\nloop: mov isr, x\npush block [31]\njmp x--, loop [17]\nend: jmp end"
    await h.load(1, assemble(src), clkdiv_int=20)       # reads much faster than pushes
    await h.burst(CTRL, 0, 0, [(0b010 << 4) | 0b010])
    got = []
    for _ in range(150):
        got += [v for v in await h.read(RD_RXF, 1, 0, 4) if v]
        if len(got) > n:
            break
    assert got == list(range(n, 0, -1)), got


@cocotb.test()
async def test_uart_tx(dut):
    """A whole program and all config registers loaded in 2 bursts; UART bytes sent from
    one TX burst."""
    h = Host(dut)
    await h.start()
    TX, DIV = 5, 2                                             # uo[0], 16 clocks per bit
    await h.load(0, prog("uart_tx.asm"), clkdiv_int=DIV, out_base=TX, out_count=1,
                 side_base=TX, out_shr=1)
    await h.burst(CTRL, 0, 0, [0b001 << 4 | 0b001])
    msg = [0x43, 0x48, 0x41, 0x4D]                             # "CHAM"
    samples = []

    async def sample():
        while True:
            await FallingEdge(dut.clk)
            samples.append(int(dut.uo_out.value) & 1)
    task = cocotb.start_soon(sample())
    await h.burst(WR_TXF, 0, 0, msg)
    await ClockCycles(dut.clk, 16 * 10 * 5)
    task.cancel()
    assert uart_decode(samples, DIV * 8) == msg


@cocotb.test()
async def test_spi_fast_sck(dut):
    """SCK at clk/6 (faster than the clk/8 spec) still moves a debug burst correctly."""
    h = Host(dut, half=3)
    await h.start()
    await h.load(0, assemble("set x, 43981\nmov y, ~x\njmp 2"))
    await h.burst(CTRL, 0, 0, [0b001 << 4 | 0b001])
    await ClockCycles(dut.clk, 20)
    pc, x, y = await h.read(RD_DBG, 0, 0, 3)
    assert (pc, x, y) == (2, 43981, 0xFFFFFFFF ^ 43981)


@cocotb.test()
async def test_host_driver_frames(dut):
    """host/chameleon.py on the RTL: the frames the driver builds for load / start / write
    are replayed byte by byte on the SPI pins, and its frame decoder reads the results."""
    from chameleon import Chameleon, encode_frame, decode_frame

    class Recorder:
        def __init__(self):
            self.frames = []

        def frame(self, tx):
            self.frames.append(bytes(tx))
            return bytes(len(tx))               # FIFO counts read as 0: room for 4 words

        def idle(self, clocks):
            pass

    rec = Recorder()
    drv = Chameleon(rec)
    drv.load(1, assemble("pull block\nmov isr, ~osr\npush block"))
    drv.start(1)
    data = [0x12345678, 0xFFFF0000, 0x0F0F0F0F, 0x80000001]
    drv.write(1, data)
    h = Host(dut)
    await h.start()
    for f in rec.frames:
        await h.raw(f)
    await ClockCycles(dut.clk, 40)
    status, got = decode_frame(await h.raw(encode_frame(RD_RXF, 1, 0, [0] * 4)))
    assert (status >> 5) & 1, hex(status)                       # engine 1 had RX data
    assert got == [d ^ 0xFFFFFFFF for d in data], [hex(v) for v in got]
    _, dbg = decode_frame(await h.raw(encode_frame(RD_DBG, 1, 0, [0] * 8)))
    assert dbg[3] == data[-1] and dbg[7] == 1 << 9, [hex(v) for v in dbg]
