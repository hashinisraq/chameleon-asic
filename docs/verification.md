# Chameleon verification

This is the verification write-up for the competition submission. It covers how
correctness was checked, what was found, the numbers, and the limits. Every result here
can be reproduced with the commands in the last section.

## 1. Strategy

Chameleon is checked at five levels. Each level catches what the others can miss:

| Level | What it checks | Where |
|---|---|---|
| Golden model | the architecture: a cycle-exact Python model of all 3 engines, FIFOs, pins, host port | `model/sim.py`, `model/test_model.py` |
| Protocols on the model | the ISA is good enough for real protocols: 44 v1 protocol tests and 3 new ones, decoded by independent reference devices | `model/test_protocols.py`, `model/test_new_protocols.py`, `model/protocols.py` |
| RTL vs model, every clock | the RTL implements the model exactly: pins, flags, host reads and every engine register compared on every clock | `verif/test_core.py` (cocotb + Icarus, with IHP's behavioural SRAM model) |
| Full chip | the SPI host port, bursts, read prefetch and pop rules; the host driver's real byte frames; gate level after hardening | `test/test.py` |
| Formal | properties that hold for every input sequence: the SPI framing (unbounded proof), FIFO bounds and the fetch pipeline (bounded) | `formal/run.sh`, `ifdef FORMAL` blocks in the RTL |

Two further checks measure the tests themselves: **functional coverage** shows what the
random test exercises, and **mutation testing** shows that deliberate bugs are caught.

## 2. Golden model and lockstep

`model/sim.py` defines the behaviour; `docs/spec.md` describes it. The RTL is never
compared against expected values typed by hand: `verif/test_core.py` runs the RTL and the
model side by side and stops at the first clock where any of these differ:

- output and output-enable pins, the 8 flags;
- the value of every host read (RX FIFO, status, debug registers);
- every engine register: PC, X, Y, OSR, ISR, counters, CRC, delay, FIFO counts, flags.

Directed lockstep tests (11):

| Test | What it targets |
|---|---|
| `test_uart_tx_v1_program` | a v1 program unchanged, UART bytes decoded |
| `test_long_program_high_addresses` | 50 instructions at addresses 200-249, 32-bit counters |
| `test_imem_host_write_rules` | IMEM writes ignored while running, accepted while stopped |
| `test_crc32_ethernet` | CRC-32 check value 0xCBF43926 |
| `test_jump_conditions` | all JMP conditions, including the precomputed x == 0, y == 0, x != y flags |
| `test_rx_pop_timing` | the engine pushes into a full RX FIFO while the host pops (slot freed the next clock) |
| `test_fetch_pipeline` | a fixed PC trace at divider 1 (prefetch hits, redirects, restart), STEP right after IMEM writes, WRAP rewritten while running, EXEC through the instruction register, divider 1.5 |
| `test_three_protocols_lockstep` | I2C controller with a clock-stretching target, UART RX and SPI loopback on the 3 engines at once |
| `test_new_protocols_lockstep` | USB full-speed TX and CRC-32 framed TX at divider 1 |
| `test_batch2_protocols_lockstep` | MIL-STD-1553, S/PDIF and the SD card command line (card model on a bidirectional pin) at once |
| `test_random_lockstep` | random programs over all 256 words, random config, random pins, random host traffic on all engines; 12 seeds x 3,000 clocks |

Result: **11 of 11 pass, 0 mismatches** over about 46,000 random clocks plus the
directed tests.

## 3. Protocol level

The model runs real protocol programs against independent reference devices and
decoders in `model/protocols.py`. These are written from the protocol specifications, not
from the model:

- **v1 suite, 44 tests:** UART (with parity, RS-485), SPI (modes 0-3, target), I2C
  (controller, target, PEC), JTAG, SWD, MDIO, CAN (TX, RX, line coder), USB low speed (TX,
  RX, line coder), HDLC, Manchester, DMX512, LIN, Modbus RTU, Wiegand, DALI, I2S, PWM,
  DShot, Microwire, RC-5 / IR, 1-Wire, PS/2, WS2812, quadrature, logic analyser and more.
  All 44 v1 programs reassemble unchanged; `docs/spec.md` section 9 lists the porting notes.
- **New in Chameleon, 3 tests:** USB full-speed TX at 12 Mbit/s, decoded by the USB
  receiver with NRZI, destuffing and EOP checks; framed serial with a hardware CRC-32
  trailer, compared with `zlib.crc32` and the CRC-32 residue.
- **Batch 2, 13 tests** (`model/test_more_protocols.py`): ARINC 429, MIL-STD-1553, SENT,
  DCC, Sony SIRC, RC-6, PDM microphone, HD44780 LCD, Qi, S/PDIF, SD card command line,
  BiSS-C, HDMI-CEC. The checks are device models and decoders with timing:
  - SENT CRC-4 uses the J2716 table method;
  - the SD card model checks every command's CRC-7 and answers with CRC-7;
  - the BiSS-C encoder model computes CRC-6, and a corrupted frame is detected;
  - the HD44780 model checks E pulse width and execution times. It found a missing data
    hold time after E in the first version of the program.
  - The CEC follower checks bit periods and acknowledges only when addressed.
  - The S/PDIF receiver checks preambles, parity and a transition at every bit boundary.
- **Host driver, 13 tests:** `host/chameleon.py` and `host/drivers.py` run through the same
  SPI frame semantics as the RTL. The driver's byte frames are also replayed on the RTL's
  SPI pins (`test/test.py::test_host_driver_frames`).

## 4. Full chip through the SPI port

`test/test.py` drives the top level `tt_um_hashinisraq_chameleon` only through its pins. It
has 6 tests:

- a debug-register burst;
- FIFO bursts, including a word cut short by CS_N and reads past the end;
- a UART program loaded and run from bursts;
- SCK at clk/6;
- the host driver's frames;
- RX reads while words arrive at every phase of a read word.

The same tests run on the gate-level netlist in the Tiny Tapeout GitHub flow.

## 5. Formal verification

The properties are in `ifdef FORMAL` blocks at the end of `src/cham_host_spi.v` and
`src/cham_engine.v`. They are ignored by synthesis, simulation and the linter.
`formal/run.sh` checks them with Yosys's built-in SAT solver.

**SPI host port (`cham_host_spi`): proved for all depths by temporal induction.** The
proof uses an independent model of the frame: bits since CS_N fell, 16 header bits then
repeating 32-bit words, and the last 32 MOSI bits. The proved properties are:

- the header (`cmd`, `eng`, `addr`) is exactly the 16 bits after CS_N falls;
- a host transaction carries exactly the 32 bits of one data word, never two in a row,
  and only after a full header;
- every completed word becomes a transaction, except an RD_RXF whose prefetch saw an
  empty FIFO: that read returned 0, so it must not pop;
- ADDR changes only when a header is taken, or after a word of WR_IMEM, WR_CFG or RD_DBG;
- the bit counters stay in range, and the read prefetch comes exactly 2 clocks after a
  header or word.

Checked against mutants: a header that does not reset the bit counter, a rotated data
word, and the RD_RXF pop bug below are each caught by the proof.

**Engine (`cham_engine`): bounded model check from reset.** This uses a formal SRAM model
(`formal/sram_formal.v`) and a shadow copy of the instruction memory written by the same
host writes. The environment allows any host action, at most one per clock (as the core
gives). The properties are:

- the TX and RX FIFO counts never exceed 4; OSR and ISR counts never exceed 32;
- the fetch state is always legal;
- **fetch correctness:** whenever an instruction can issue, the program instruction
  register equals imem[PC]. In LOAD the SRAM output is imem[PC]; in FULL it is imem[fetch
  address]. After a host EXEC, the program instruction is back in the IR.

Result: no violation within 6 clocks from reset (about 5 minutes). At that depth the
check catches mutants that break fetch: an IMEM write that does not empty the pipeline,
an EXEC that does not restore the program instruction, and a wrong save during LOAD (each
found in under a minute). It misses the WRAP-rewrite mutant, which needs more clocks; a
directed test catches that one. The check is bounded because the two
256 x 32 memories and the 32-bit datapath make the SAT problem large (depth 10: 4.3
million variables; it did not finish in 25 minutes). `bash formal/run.sh 8` runs a deeper
check. The fetch pipeline is also covered by
the directed and random lockstep tests and by mutants 1-4 below.

## 6. Functional coverage

`verif/coverage.py` replays the random lockstep test's exact stimulus
(`verif/stimulus.py`, same seeds) on the model and records 157 coverage points. Since the
RTL matches the model on every clock of that test, these points were exercised in the RTL
too. The points are:

- every JMP condition taken and not taken;
- WAIT sources and polarities;
- IN sources and OUT destinations, plus autopush, autopull and stalls;
- PUSH / PULL variants and stalls;
- all 64 MOV destination x source pairs, plus the MOV operations;
- SET destinations and system sub-operations;
- shift counts 1, 2-31 and 32;
- side-set and delays;
- the four line-code modes, stuff bits and receive errors;
- fetch events: prefetch hit, redirect, issue held over a refill, IMEM write, EXEC, STEP;
- host corner cases;
- integer and fractional dividers;
- two engines driving one pin.

The first measurement found a weakness in the random test itself. Two of every three
engine-clocks were spent stuck in WAITs on random pins and flags, and random delays
(average 15 ticks) idled the rest. Only 14 of 64 MOV pairs ran. The stimulus was changed:

- most WAITs became other instructions;
- delay 0 is the most common;
- MOV operands are biased to defined codes;
- some PUSH / PULL are non-blocking.

The RTL test passed again with 0 mismatches. Coverage went from 63.7 % to the current
figure in `verif/coverage_report.md` (92.4 % at the time of writing). The remaining points
are mostly RX-FIFO-full stalls; the random host reads the FIFO too often for those.
`test_rx_pop_timing` covers them directly.

## 7. Mutation testing

`verif/mutate.py` puts one deliberate bug at a time into the RTL and runs the test
suites; the result is in `verif/mutation_report.md`. The 15 mutants cover:

- the fetch pipeline (4);
- jump flags and decrement (2);
- the RX and TX FIFOs (2);
- autopull, wrap and the CRC (3);
- pin priority and input synchronizer (2);
- the SPI port (2).

**All 15 are caught.** Two survived the first run, and each led to a new directed test:

- *Prefetched word used without checking its address.* This only matters when WRAP is
  rewritten while the engine runs. `test_fetch_pipeline` now rewrites WRAP at several
  phases while running.
- *RD_RXF pops a word that arrived during the read.* The earlier read test had the FIFO
  always non-empty. `test_rx_read_while_words_arrive` reads far faster than the engine
  pushes, so words land at every phase of a read word. The SPI induction proof catches
  this mutant as well.

## 8. Physical sign-off

`docs/spec.md` section 7 has the full run history (13 local runs and the GitHub runs).

- **Run 12 (committed config, 50 MHz):**
  - setup slack +1.25 ns at the slow corner (1.08 V, 125 C), +7.46 ns typical, +10.42 ns fast;
  - hold met in all corners;
  - 0 routing DRC errors;
  - LVS "Circuits match uniquely".
  - This run skipped the IR-drop report locally, for the reason below.
- **60 MHz trial (run 13):** -3.76 ns at the slow corner, so the sign-off clock is 50 MHz.
  The typical corner meets 60 MHz with 3.9 ns to spare; this is not a sign-off.
- **IR-drop report:**
  - It fails with the official Tiny Tapeout flow (LibreLane 3.1.0rc1 and 3.1.0.dev8), for
    this design and for the unmodified Tiny Tapeout SRAM example.
  - `tools/check_sram_band.py` compares the macro's LEF with its GDS. The reported shorts
    are against a Metal4 obstruction band in the LEF at a place where the GDS has no
    Metal4 (0 of 32 power columns).
  - Reported to Tiny Tapeout (ttihp-cmos5l-sram-example issue #1 and Discord). The LEF is
    not edited here; the fix follows Tiny Tapeout's answer.

## 9. Limits

- The golden model, the RTL and most tests were written with AI assistance
  (`docs/ai_usage.md`), so the model is not independent of the RTL by authorship. Four
  things reduce that risk:
  - the protocol decoders and reference devices check behaviour against the protocol
    specifications;
  - `zlib` is the reference for CRC-32;
  - the 44 v1 tests come from the earlier v1 chip;
  - mutation testing checks that the tests catch real bugs.
- The engine formal check is bounded (6 clocks from reset).
- The SPI host link carries less than 12 Mbit/s of FIFO data. USB full-speed packets and
  fast CRC frames must fit the 4-word TX FIFO, and 10BASE-T is not supported
  (`docs/spec.md` section 9b).
- Gate-level simulation and the precheck run in the Tiny Tapeout GitHub flow, which
  currently stops at the IR-drop report (section 8).

## 10. Reproducing

```bash
python3 model/test_model.py                 # model and assembler
python3 model/test_protocols.py             # v1 protocol suite (44)
python3 model/test_new_protocols.py         # USB full speed, CRC-32 frames
python3 model/test_more_protocols.py        # protocol batch 2 (13)
python3 host/test_host.py                   # host driver
cd verif && SEEDS=12 make && cd ..          # RTL vs model lockstep (default SEEDS=6)
cd test && make && cd ..                    # full chip through the SPI pins
python3 verif/coverage.py                   # writes verif/coverage_report.md
python3 verif/mutate.py                     # writes verif/mutation_report.md (about 2 min)
bash formal/run.sh                          # needs yosys (sudo apt install yosys)
```
