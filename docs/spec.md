# Chameleon: specification (draft 1)

Chameleon is a reprogrammable protocol engine for the Tiny Tapeout IHP SG13CMOS5L shuttle
(8x4 tiles). A host loads programs over SPI; **3 engines** run them at the same time with
cycle-exact pin timing. It is the second generation of
[tt-protocol-emulator](https://github.com/hashinisraq/tt-protocol-emulator) (v1): same
programming model, now with SRAM program memory, a 32-bit datapath and 32-bit instructions.

Status of this draft: engine, core, model, assembler, lockstep verification (phase 1),
SPI host port with bursts, chip top and SRAM macro placement (phase 2) are done. Deep FIFOs
in SRAM and the protocol set follow.

## 1. What changes from v1

| | v1 | Chameleon |
|---|---|---|
| Program memory | 32 x 16 bit per engine, flip-flops | **256 x 32 bit per engine (768 words in total), IHP SRAM macro** |
| Instruction | 16 bit, side-set shares the delay field | **32 bit: 5-bit delay always, 3 side-set pins, 20-bit argument** |
| Datapath (X, Y, OSR, ISR, FIFO words) | 16 bit | **32 bit** |
| CRC unit | 1-16 bit | **1-32 bit** (CRC-32 / Ethernet FCS) |
| SET immediate | 5 bit | **16 bit** |
| Shift count | 1-16 | **1-32** |
| Jump range | 32 words | **256 words** (9-bit field, for a future larger memory) |
| v1 programs | | **reassemble unchanged** (see §8) |

## 2. Instruction format

```
 31  29 28    24  23   22  20  19                                   0
[  op  ][ delay ][ sen ][ side ][               args                ]
```

- `delay` 0-31: extra ticks after the instruction completes.
- `sen` = 1: drive the side-set pins (SIDE_COUNT of them, 0-3) with `side` at issue.
- `args[19:16]` is the selector of every instruction (condition, source, destination,
  sub-operation). Selector values not listed are reserved: they do nothing (JMP: not taken,
  IN source: zeros, OUT / MOV destination: none).

| op | Instruction | args |
|---|---|---|
| 0 | `JMP cond, addr` | [19:16] cond, [8:0] address |
| 1 | `WAIT pol, src, idx` | [19] polarity, [18:17] source (pin, gpio, flag), [4:0] index |
| 2 | `IN src, n` | [19:16] source, [5:0] count (1-32, 0 = 32) |
| 3 | `OUT dst, n` | [19:16] destination, [5:0] count |
| 4 | `PUSH` / `PULL` | [19] pull, [18] iffull / ifempty, [17] block |
| 5 | `MOV dst, op src` | [19:16] destination, [15:14] op (none, invert, bit-reverse), [13:10] source |
| 6 | `SET dst, imm` | [19:16] destination, [15:0] immediate |
| 7 | system | [19:16] sub-op: flag set, flag clr, crc reset, crc on, crc off, irq, lc reset; [7:0] index |

Operand codes, line coder behaviour and stall rules are those of v1
([docs/isa.md in v1](https://github.com/hashinisraq/tt-protocol-emulator/blob/main/docs/isa.md)),
widened to 32 bits:

- JMP conditions: always, !x, x--, !y, y--, x!=y, pin, !osre.
- IN sources: pins, x, y, null, isr, osr, crc. OUT destinations: pins, x, y, null, pindirs, pc, isr.
- MOV destinations: pins, x, y, pindirs, crc, pc, isr, osr. MOV sources: pins, x, y, null,
  status, isr, osr, crc.
- `in pins, n` and `mov x, pins` read pins IN_BASE + i modulo 20.
- Pin writes (OUT_COUNT, SET_COUNT) clamp to 20 pins.

## 3. Configuration registers (32 bit, per engine)

| Reg | Fields |
|---|---|
| 0 CLKDIV | [15:0] integer (0 = 65536), [23:16] fraction /256 |
| 1 PINS | [4:0] OUT_BASE, [9:5] OUT_COUNT, [14:10] IN_BASE, [19:15] SET_BASE, [24:20] SET_COUNT, [29:25] SIDE_BASE |
| 2 SHIFT | [1:0] SIDE_COUNT, [2] SIDE_PINDIR, [7:3] JMP_PIN, [8] OUT_SHR, [9] IN_SHR, [10] AUTOPULL, [11] AUTOPUSH, [16:12] PULL_THRESH (0 = 32), [21:17] PUSH_THRESH (0 = 32) |
| 3 WRAP | [8:0] WRAP_BOTTOM, [17:9] WRAP_TOP |
| 4 CRC_POLY | [31:0] |
| 5 CRC_INIT | [31:0] |
| 6 CRC_CFG | [5:0] width (1-32, 0 = 32), [6] snoop IN instead of OUT |
| 7 LINECODE | [1:0] mode (off, NRZ, NRZI, Manchester), [5:2] STUFF_N, [6] STUFF_ANY, [7] differential |

## 4. Instruction memory in SRAM

Each engine has its own `RM_IHPSG13_1P_256x32_c2_bm_bist` (256 x 32, single port,
registered read) from the IHP open PDK.

- **Fetch (timing fix 2).** The engine executes from an instruction register (IR), never
  straight from the SRAM output, and the SRAM reads one instruction ahead: the predicted
  next PC, which is the next PC with wrap, or the target of IR if IR is an unconditional
  JMP. The count field (n = 1-32) is predecoded into the IR.
  - Completing an instruction whose next PC is the prediction costs nothing: sequential
    code, wrap, not-taken conditional JMP, unconditional JMP (also a jump to itself).
  - Any other PC change (taken conditional JMP, OUT PC, MOV PC, line-code error vector,
    a host EXEC that jumps) is a redirect: the SRAM reads the new PC and the next clock
    loads the IR (one LOAD clock).
  - An issue that falls due during that clock (divider tick with delay 0, or STEP) is kept
    and issues on the next clock. So a redirect adds one clock only when the next
    instruction was due on the very next clock: divider 1 and delay 0. With delay 1 or
    more, or a divider of 2 or more, timing is unchanged.
  - After a restart the first instruction issues one clock later (one LOAD clock).
- **Host writes.** Allowed only while the engine is disabled (ignored otherwise). A write
  empties the fetch pipeline; the IR is reloaded two clocks later (a STEP in between waits).
- **Host EXEC.** The word goes into the IR for one clock; the program instruction is kept
  in a save register and put back after it.
- **Reset.** The SRAM has no reset; the host loads a program before enabling an engine.

## 5. Host interface

**Core level.** One transaction per clock: command, engine, 9-bit address, 32-bit data.
Commands: WR_IMEM 1, WR_CFG 2, WR_TXF 3, RD_RXF 4, RD_STATUS 5, CTRL 6, EXEC 7, STEP 8,
RD_DBG 9. EXEC and STEP are registered: the instruction runs in the cycle after the
transaction (keeps the host data bus out of the engines' execute path). A RD_RXF frees its FIFO
slot for the engine from the next cycle. RD_DBG addresses: 0 PC, 1 X, 2 Y, 3 OSR, 4 ISR, 5 CRC, 6 FLAGS,
7 `{enabled[9], irq[8], rx_count[6:4], tx_count[2:0]}`.

**SPI port** (`cham_host_spi.v`): mode 0, MSB first, pins ui[0] SCK, ui[1] CS_N, ui[2] MOSI,
uo[7] MISO.

- Frame: a 16-bit header `[15:12] CMD, [11:9] ENG, [8:0] ADDR`, then any number of 32-bit
  data words while CS_N stays low (a **burst**). Each complete word is one transaction.
- ADDR auto-increments after each word for WR_IMEM, WR_CFG and RD_DBG: a whole program, all
  8 config registers or all 8 debug registers move in one burst.
- MISO: the 16-bit status during the header (snapshot when CS_N falls: [2:0] TX FIFO
  full, [6:4] RX FIFO not empty, [10:8] IRQ), then the read data of each word.
- Reads are prefetched through a side-effect-free peek port when a word starts.
  RD_RXF pops only when the word completes and only if the FIFO was not empty when it
  started: a word cut short by CS_N pops nothing, and reading past the end returns 0
  without losing data.
- Timing: SCK period >= 8 clk (high and low >= 3 clk), CS_N low >= 4 clk before the first
  SCK edge, high >= 4 clk between frames. At 50 MHz: SCK 6.25 MHz, one 32-bit word every
  5.1 us in a burst (about 195,000 words/s).

## 6. Timing rules

CRC: absorbs at most 8 bits per IN / OUT (the first 8 wire bits of a wider shift).

Unchanged from v1: 2-flop input synchronizer, divider tick when acc + 256 >= div, side-set
at issue even when stalled, delay after completion, flags visible next cycle (higher engine
wins), highest engine owns a contested pin, CRC update pipelined by one clock.

New: a redirect (taken conditional JMP, OUT / MOV PC, error vector) adds one clock if the
next instruction is due on the next clock (divider 1 and delay 0); see section 4.

## 7. Physical design

- 8x4 tiles (1724.16 x 710.64 um). The three 256x32 macros (416.64 x 118.78 um each) sit on
  the bottom edge at x = 14.60, 666.52 and 1295.96 um, flipped (FS) so their pins face the
  logic.
- The tile's power grid is one layer of vertical Metal4 stripes, the same layer as the
  macro power pins, so OpenROAD cannot connect the macros by itself. The
  `Project.ExtendPowerStripes` step (`librelane_plugin_sram_pdn.py`, `odb_stripes.py`, from
  the [Tiny Tapeout IHP CMOS5L SRAM example](https://github.com/TinyTapeout/ttihp-cmos5l-sram-example),
  unchanged, based on Ken Pettit's design) lays stripes on the macro power columns after
  OpenROAD.GeneratePDN. Sign-off checks for the macros: the step's log lists the stripes it
  placed, LVS must match, and `irdrop.rpt` must report all VPWR / VGND shapes connected.
- Macro inputs: A_DLY tied high, BIST ports tied off, as in the example. The address is the
  predicted next PC, or the redirect target; the output goes into the instruction register.
- SRAM clock-to-output from the liberty files: 6.4 ns slow corner, 3.8 ns typical. Sign-off
  at 50 MHz (CLOCK_PERIOD 20); 60 MHz misses by 3.76 ns at the slow corner (run 13).
- Macros: 3 x 49,500 um2. Placement density target 60 %.
- First GDS run (60 % density) failed in global placement (GPL-0302: not enough free area).
  Fix: the CRC unit absorbs at most 8 bits per instruction instead of 32 (its 32-step
  network was 30 % of an engine; every program feeds 1-8 bits per instruction), which
  cut the cell area by 18 %, and the density target went to 70 %.
- Second run placed but failed in detailed routing (DRT-0218 on 7 nets after a congested
  global route). Fix: the SRAM power step lays only the required stripe pairs
  (EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER false), freeing Metal4 tracks above the macros
  (CMOS5L has only Metal1-4 and TopMetal1), and the density target is back to 60 %.
- Third run (local) still failed in detailed routing. Fix: each engine now selects its own
  host read value (debug register or RX FIFO head) and sends 32 wires to the core,
  instead of its ~230-bit debug bus going to one central mux across the chip.
- Run 3 metrics: 595,000 um2 of standard cells (523,600 after synthesis, plus 102,000 of
  buffers) filled 61 % of the free area; routability inflation pushed placement density to
  81 % and global routing used 91 % of Metal2-Metal4, so detailed routing could not finish.
  Setup slack +8.4 ns at 50 MHz, hold clean. Fix: 256 x 32 macros (118.78 um tall instead
  of 191.34, frees about 90,000 um2), synthesis for area (SYNTH_STRATEGY AREA 2), hold
  margin 0.05 ns, and the clock target raised to 60 MHz since timing has room.
- Run 4 (256 x 32): placement 42.6 % standard cells, routing complete with 0 DRC errors.
  Two issues: a tile power stripe shorted to macro 0 (it started at x = 3.36, under the
  first stripe), failing the IR drop connectivity check; and setup slack -5.6 ns at 60 MHz
  (the +8.4 ns of run 3 was not sign-off timing, and AREA synthesis is slower). Fix: macros
  at x = 14.60, 666.52, 1295.96 with the full stripe pairs over the arrays
  (EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER true), SYNTH_STRATEGY DELAY 0 (both reverted in
  run 6, see below), sign-off at 50 MHz
  (CLOCK_PERIOD 20). 60 MHz needs a shorter critical path in the RTL (next step).
- Run 5 (macros at n = 1, 59, 115, every-other stripe pairs, DELAY 0): power-grid
  violations fell from 13,060 to 318 and the short into macro 0 was gone, but detailed
  routing ended with 589 DRC errors (the 110 extra full-height Metal4 stripe pairs and the
  larger DELAY netlist), leaving one signal net shorted to VPWR over macro 1. Fix: keep the
  macro positions, back to EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER false and AREA 2.
- Run 6 (half stripe pairs): routing clean, but a VPWR stripe again overlapped the macro's
  own Metal4 (macro x + 4.26 um, y 77-83 um), as in run 4. With full pairs (run 5) that
  short does not occur, so full pairs are required for this macro. Run 7 follows the
  official Tiny Tapeout SRAM example exactly: EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER true and
  no ROUTING_OBSTRUCTIONS (the Metal4 ban over the macros, taken from another entry, left
  too few Metal4 tracks next to the full stripe pairs in run 5), with AREA 2 synthesis.
- Run 7: routing clean; the IR drop check fails with 49 PSM-0043 shorts and PSM-0069. Every
  IHP SRAM LEF splits each VDD! / VDDARRAY! column with a Metal4 obstruction band (macro y
  39.085-45.205) and the ExtendPowerStripes step lays one stripe over the whole column. The
  unmodified official example fails the same way with LibreLane 3.1.0.dev8 (it passed with
  dev4): TinyTapeout/ttihp-cmos5l-sram-example issue #1. A local run with the IR drop step
  skipped (not committed) completed: routing 0 DRC errors, Netgen LVS "Circuits match
  uniquely", hold met in all corners, setup at 50 MHz: typ +3.04 ns, fast +8.92 ns, slow
  -7.03 ns. The worst path started at the SPI port's data register and ran through the
  EXEC instruction into the execute logic.
- Timing fix 1: host EXEC / STEP are registered (the instruction runs one cycle later), and
  the JMP conditions x == 0, y == 0 and x != y are kept in flip-flops updated with X / Y.
  A host RX FIFO read frees its slot for the engine from the next cycle (it used to free it
  in the same cycle, which put the host command decode into the engine's stall logic: the
  second group of worst paths).
- Run 9 (timing fix 1, local, IR drop skipped): setup slack at 50 MHz slow -7.14 ns, typ
  +3.22 ns, fast +8.18 ns, hold met. Every worst path starts at an SRAM: clock 1.39 ns +
  SRAM clock-to-output 5.48 ns, then about 20 ns of decode and execute logic in the same
  cycle. So the fix is structural. The same run ended with 284 routing DRC shorts (all but
  12 on one net, routed through SRAM 1 at macro height) and an LVS net-count mismatch.
- Timing fix 2: instruction register with one-ahead SRAM read (section 4), so execute
  paths start at a flip-flop; timing-driven global placement (PL_TIMING_DRIVEN).
- Run 10 (timing fix 2, plus FP_OBSTRUCTIONS keeping cells out of the columns beside the
  macros): estimated slow-corner slack before routing -1.65 ns (from -7.14), but global
  routing overflowed (Metal2 83 %, Metal3 86 %) and detailed routing stopped (DRT-0218).
  The obstructions took about 57,000 um2 from placement; removed again, and the density
  target lowered to 55 % to spread the cells. The worst path before routing started at the
  EXEC-valid flip-flop (fanout 81, the EXEC / program mux in front of all decode). Fix: a
  host EXEC word is loaded into the IR itself (the program instruction is saved and
  restored after it), so the execute logic reads the IR with no mux.
- Run 11 (timing fix 3, density 55, local, IR drop skipped): global routing Metal2 66 %,
  Metal3 75 %, Metal4 18 %. Setup at 50 MHz: slow -0.51 ns on one path only (next path
  +0.40 ns), typ +6.98 ns, fast +10.05 ns; hold met. The path starts at the input
  synchronizer of uio[7], one flip-flop driving all three engines across the chip
  through a weak buffer. Detailed routing ended with 504 DRC errors: three nets routed
  through SRAM 1 (x 650-1100, y 50-100) on Metal2-4, shorting into the macro and the power
  stripes over it; LVS failed with them.
- Fix 4 (configuration only): ROUTING_OBSTRUCTIONS on Metal2, Metal3 and Metal4 over the
  three SRAM bodies (y 3.78-121.8; the signal pins at y 122.30-122.56 stay free), and
  timing repair with a 0.3 ns setup target after placement, 0.2 ns after global routing,
  plus the post-global-routing timing repair (RUN_POST_GRT_RESIZER_TIMING).
- Run 12 (fix 4, 50 MHz, local, IR drop skipped): the harden completes. Setup slow
  +1.25 ns, typ +7.46 ns, fast +10.42 ns; hold met; routing 0 DRC errors; LVS "Circuits
  match uniquely". 50 MHz is closed at the slow corner (1.08 V, 125 C).
- Run 13 (same, CLOCK_PERIOD 16.667, local experiment, not committed): setup slow
  -3.76 ns on 398 paths, typ +3.86 ns, fast +7.70 ns; 583 routing DRC errors at SRAM 1
  and 7 LVS errors. Signed-off clock: 50 MHz. At the typical corner (1.2 V, 25 C) the
  analysis meets 60 MHz with 3.9 ns to spare; this is not a sign-off at 60 MHz.
- GitHub gds run (official tt-gds-action, LibreLane 3.1.0rc1): fails at the IR-drop
  report like dev8 (49 PSM-0043, PSM-0069); everything before it passes. Analysis
  (`tools/check_sram_band.py`): the macro's VDD! Metal4 columns end at y 38.825 and its
  VDDARRAY! columns start at y 45.465; the LEF has a Metal4 OBS rect over all 32 columns
  at y 39.085-45.205, but the GDS has no Metal4 there. The stripes cross no real metal, so
  the shorts come from the LEF abstraction. Reported on TT issue #1 and the TT Discord;
  waiting for TT's answer on the accepted path (the LEF is not changed here).

## 8. Verification

The full write-up, with formal checks, coverage and mutation testing, is
[verification.md](verification.md). Summary of the simulation tests:

- Golden model `model/sim.py` (cycle accurate), assembler `model/asm.py`, self-tests.
- Lockstep (`verif/`): the RTL with the IHP SRAM behavioral model against the model,
  compared every clock (pins, flags, host reads, every engine register).
  - v1 UART program unchanged; 50-instruction program at addresses 200-249 with 32-bit
    counters; host write rules; CRC-32 check value 0xCBF43926.
  - Fetch pipeline: fixed PC trace at divider 1 (unconditional JMP, not-taken and taken
    conditional JMP, JMP reached by a redirect, jump to itself, restart), STEP right after
    IMEM writes, fractional divider 1.5 with taken jumps, EXEC words through the IR
    (back to back, then STEP, during a refill after rewriting the word at the PC, a jump).
    Random tests include fractional dividers.
  - Three v1 programs at once against reference devices: I2C controller with a
    clock-stretching I2C target, UART RX, SPI mode 0 loopback.
  - Random programs over all 256 words, random config, pins and host traffic.
- Deliberate bugs: `verif/mutate.py` (15 RTL mutants, all caught), see verification.md.
- Full chip through the SPI port (`test/`, RTL and gate level): debug burst, FIFO bursts
  with an aborted word and reads past the end, UART from a TX burst, SCK at clk/6, host
  driver frames replayed byte by byte, RX reads while words arrive at every phase of a
  read word.
- v1 protocol suite on the model (`model/test_protocols.py`, 44 tests) and host driver
  tests (`host/test_host.py`), see sections 9 and 10.

## 9. Running v1 programs

All 44 v1 programs assemble unchanged. The v1 protocol test suite (`model/test_protocols.py`,
44 tests ported from tt-protocol-emulator) passes on the golden model with these changes:

- **Host word format.** A v1 16-bit FIFO word is the upper half of a 32-bit word where bits
  are shifted at the top end: TX words of a program with OUT and OUT_SHR = 0 (MSB first),
  RX words of a program with IN and IN_SHR = 1 (LSB first). RX words cut to 16 bits give
  the v1 values (`mov isr, ~null` and `mov x, status` give 32 ones). The host driver does
  this with `load(..., v1_words=True)`.
- **One program line.** `modbus_rtu_tx.asm`: `mov osr, ::crc` reverses all 32 bits, so the
  16-bit CRC lands in OSR[31:16]; one added `out null, 16` drops the low half.
- **Divider 1.** A taken conditional jump with delay 0 costs one more clock at divider 1
  (section 4). Programs whose timing depends on it run at divider 2 or more, where
  timing is identical to v1: the Manchester loopback, DMX512, LIN, Modbus, Wiegand, DALI
  and PWM tests run at divider 2 (periods doubled), and `i2c_target.asm` (SCL polling)
  needs divider 2 instead of 1. All host drivers refuse a divider below 2.
- **IMEM writes** need the engine stopped (v1 allowed them while running).
- A restart costs one clock before the first instruction (one LOAD clock); a decoder that
  treats the reset level of a line as an edge sees it (`wiegand_decode` now starts at idle).

## 9b. New protocols (Chameleon only)

Written for Chameleon's 32-bit words and its fetch timing; `model/test_new_protocols.py`
checks them with independent decoders, `verif/test_core.py` runs both in RTL lockstep
(at CLKDIV 1, where taken jumps matter), and `host/drivers.py` has a driver for each.

- **USB full speed TX** (`programs/usb_fs_tx.asm`, 8 instructions): 12 Mbit/s at
  f_clk = 48 MHz, CLKDIV 1, 4 ticks per bit, no fractional jitter. NRZI and bit stuffing
  in the line coder. The host sends the line bit count first (stuffed bits included,
  computed by the driver), so the bit loop is `out pins, 1` + `jmp x--, bit [2]`: the
  jump's delay hides the taken-jump clock, and the loop never has to test the FIFO.
  EOP is SE0 for 2 bits then J.
- **Framed serial with a hardware CRC-32 trailer** (`programs/crc32_frame_tx.asm`,
  15 instructions): DATA / CLK / FRAME, LSB first, any CLKDIV. The CRC unit (poly
  0x04C11DB7, init all ones) runs over the payload; the trailer is `~crc` bit-reversed,
  i.e. the zlib / Ethernet CRC-32 sent little endian. The receiver's CRC-32 over payload
  and trailer gives the residue 0x2144DF1C.
- **Host link bandwidth.** The SPI host port carries at most about f_clk / 10 bit/s of FIFO
  data (SCK = f_clk / 8 plus the header), below 12 Mbit/s. So a USB packet, or a fast
  CRC frame, must fit the 4-word TX FIFO: the driver pauses the engine (it waits at its
  PULL between packets), writes the whole packet and resumes it without restart. USB:
  SYNC, PID and up to 8 data bytes with CRC16, enough for tokens, handshakes and
  low-speed-size data packets.
- **10BASE-T is not included.** Its minimum frame (preamble to FCS, 72 bytes) is larger
  than the TX FIFO and the host link is slower than 10 Mbit/s, so a frame cannot be
  streamed. It would need a larger TX buffer (planned phase 3, a FIFO in spare SRAM
  words), not a different program.

## 9c. Protocol batch 2 (Chameleon only)

Thirteen more protocols, programs only (no RTL change). `model/test_more_protocols.py`
checks each against an independent decoder or device model in `model/protocols.py`; the
device models check timing too (pulse widths, execution times, CRCs). MIL-STD-1553, S/PDIF
and the SD card command line also run together in RTL lockstep
(`verif/test_core.py::test_batch2_protocols_lockstep`).

| Program | Protocol | What it shows |
|---|---|---|
| `arinc429_tx.asm` (7 instructions) | ARINC 429, 12.5 / 100 kbit/s | one FIFO word = one 32-bit ARINC word; bipolar RZ through the line coder's NRZ with LC_DIFF |
| `mil1553_tx.asm` (21) | MIL-STD-1553, 1 Mbit/s | Manchester II from the line coder (polarity by LC_DIFF), command / data syncs, words back to back with no gap: the next header is read inside the last half bit |
| `sent_tx.asm` (28) | SENT (SAE J2716) | CRC-4 from the CRC unit (seed 5 times x^4 as CRC_INIT gives the standard's table result), pulse lengths 12 + value ticks, pause pulse absorbs host delays |
| `dcc_tx.asm` (15) | DCC (NMRA) | 60 / 100 us halves on an H-bridge, idle preamble when the host has nothing to send |
| `ir_tx.asm` (existing) | Sony SIRC, Philips RC-6 | host data only: mark / space words |
| `pdm_mic.asm` (2) | PDM microphones | clock and 32 one-bit samples per RX word |
| `hd44780.asm` (14) | HD44780 LCD, 4-bit bus | E pulses, data hold after E falls (found by the LCD model), 40 us / 1.6 ms execution waits |
| `qi_tx.asm` (11) | Qi (WPC), 2 kbit/s | differential bi-phase (biphase mark) with the level kept in ISR |
| `spdif_tx.asm` (50) | S/PDIF / AES3 framing | biphase mark, B / M / W preambles as per-cell transition flags, parity; 49.152 MHz gives exact 48 kHz |
| `sd_cmd.asm` (82) | SD card command line | command CRC-7 from the CRC unit; the response is read and its CRC-7 recomputed by replaying the received bits through the CRC unit (CRC_SNOOP_IN is one setting for both directions) |
| `biss_c.asm` (29) | BiSS-C encoders | acknowledge and start detection, position up to 32 bits, CRC-6 absorbed while receiving (CRC_SNOOP_IN) |
| `hdmi_cec.asm` (23) | HDMI-CEC | open drain through the output enable, start bit, EOM, ACK slot read at 1.05 ms |

Limits: one initiator on the CEC bus (no arbitration); SD responses of 48 bits (R1, R3,
R6, R7; not R2); S/PDIF channel status bits are sent as 0; the host keeps the S/PDIF TX
stream fed (3.4 Mbit/s at 48 kHz, within the link).

## 10. Host driver

`host/chameleon.py` (MicroPython compatible): frames and bursts as in section 5,
`SpiTransport` for silicon (one CS-framed byte string per call), `SimTransport` for the
golden model with the RTL's frame semantics (status snapshot, read prefetch, RD_RXF pops
only words that were there when the word started, address auto-increment).

- `load()` writes a program in one burst and all 8 config registers in another;
  `write()` sends TX words in bursts sized to the free FIFO slots (from the debug count
  register); `read_all()` reads every waiting RX word in one burst; `debug_all()` reads
  all 8 debug registers in one burst.
- `host/drivers.py`: UART TX / RX, SPI controller (modes 0-3), I2C controller, on the v1
  programs with the v1 word format; USB full speed TX and CRC-32 framed TX (section 9b);
  ARINC 429, MIL-STD-1553, SENT, DCC, S/PDIF, Qi, SD command line, BiSS-C, HDMI-CEC,
  HD44780 and PDM microphone (section 9c).
- Checked on the model (`host/test_host.py`) and on the RTL: `test/test.py` replays the
  driver's frames byte by byte on the SPI pins and decodes the replies with the driver.
