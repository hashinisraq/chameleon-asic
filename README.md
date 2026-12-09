![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Chameleon: Programmable Protocol Engine

A reprogrammable protocol engine for the
[Jane Street protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/),
on [Tiny Tapeout](https://tinytapeout.com) (IHP SG13CMOS5L, 8x4 tiles). A HYMUX project.

Instead of fixed UART / SPI / I2C blocks, Chameleon has **3 programmable pin engines**. A
protocol is a program, loaded over SPI, so the chip can learn protocols after it is made.

- **3 engines** running different protocols at the same time, cycle-exact timing
- **256 x 32-bit program memory per engine, 768 words in total** (IHP SRAM macros), read one
  instruction ahead into an instruction register: sequential code, wrap and unconditional
  jumps cost no extra clock
- 50 MHz sign-off now, 60 MHz target
- 32-bit instructions: 8 opcodes, 5-bit delay, up to 3 side-set pins, 16-bit immediates
- SPI host port with bursts: a whole program, all registers or a FIFO stream in one frame
- 32-bit datapath, CRC unit 1-32 bits (CRC-32 / Ethernet), line coder (NRZ, NRZI,
  Manchester, bit stuffing), cross-engine flags, debug port
- Second generation of [tt-protocol-emulator](https://github.com/hashinisraq/tt-protocol-emulator):
  all 44 v1 programs reassemble unchanged, and the 44-test v1 protocol suite passes
- Python host driver (MicroPython compatible) with ready-made UART, SPI and I2C drivers

- Specification: [docs/spec.md](docs/spec.md)
- Verification write-up: [docs/verification.md](docs/verification.md)
- Use of AI: [docs/ai_usage.md](docs/ai_usage.md)
- Datasheet (Tiny Tapeout): [docs/info.md](docs/info.md)
- GDS viewer: the repository's GitHub Pages site, after a gds run

## Status

| Phase | Content | State |
|---|---|---|
| 1 | engine + SRAM fetch, core, golden model, assembler, lockstep verification | done |
| 2 | SPI host port with bursts, chip top, SRAM macros in the layout, GDS | done: harden passes at 50 MHz locally; the official flow stops at the IR-drop report (Tiny Tapeout issue, see docs/spec.md §7) |
| 3 | deep FIFOs and data buffers in SRAM | not planned for this tapeout (routing and timing are at their limit) |
| 4 | protocol programs and tests, host driver | done: v1 suite 44 of 44, USB full speed TX and CRC-32 framed TX (new), host driver with drivers for both; 10BASE-T left out (host link slower than 10 Mbit/s, frame larger than the FIFO) |
| 5 | formal, coverage, mutation, write-up | done: SPI port proved by induction, engine bounded check, 92 % functional coverage, 15 of 15 mutants caught, docs/verification.md, docs/ai_usage.md |

## Verification

| Check | Result |
|---|---|
| Model and assembler self-tests | 4 of 4 |
| v1 protocol suite on the golden model (UART, SPI, I2C, JTAG, SWD, MDIO, CAN, USB LS, HDLC, DMX512, LIN, Modbus, ...) | 44 of 44 |
| New protocols on the model: USB full speed TX (12 Mbit/s at 48 MHz), CRC-32 framed TX vs zlib | 3 of 3 |
| Host driver on the model (bursts, v1 word format, UART / SPI / I2C / USB FS / CRC-32 frame drivers) | 11 of 11 |
| Host driver frames replayed on the RTL SPI pins | pass |
| I2C controller + UART RX + SPI on 3 engines at once, RTL vs model every clock | pass |
| USB full speed TX + CRC-32 framed TX at CLKDIV 1, RTL vs model every clock | pass |
| RTL (with the IHP SRAM model) vs golden model, compared every clock | 9 directed tests + random |
| Random programs over all 256 words, random config (fractional dividers too), pins and host traffic | 12 seeds x 3,000 cycles per run, 0 mismatches |
| Fetch pipeline: fixed PC trace (jumps, redirects, restart), STEP after IMEM writes, divider 1.5, EXEC through the IR | pass |
| Deliberate fetch bugs (no prefetch hit, JMP not predicted, pending issue dropped, write not emptying the pipeline, EXEC save / restore) | all caught |
| Full chip through the SPI port (`test/`): debug burst, FIFO bursts, UART, fast SCK, host driver frames, RX reads while words arrive | 6 of 6 |
| Formal: SPI host port framing, transactions and RX pop rule (`formal/run.sh`) | proved for all depths (induction) |
| Formal: engine FIFO bounds and fetch correctness (IR = imem[PC]) | no violation in 6 clocks from reset (bounded) |
| Functional coverage of the random lockstep test (`verif/coverage.py`) | 145 of 157 points (92.4 %) |
| Mutation testing: 15 deliberate RTL bugs (`verif/mutate.py`) | 15 of 15 caught |
| Verilator `-Wall` lint, full chip | clean |
| LibreLane, run 8 (local) | routing 0 DRC errors, LVS clean, 42.5 % standard-cell utilisation |
| LibreLane, run 9 (local) | slow corner -7.14 ns at 50 MHz (paths start at the SRAM output), one net routed through an SRAM |
| LibreLane, run 10 (local, timing fix 2) | slow corner about -1.65 ns before routing; routing overflowed (cell-free boxes beside the SRAMs, removed again) |
| LibreLane, run 11 (local, timing fix 3) | slow corner -0.51 ns at 50 MHz on one path (typ +6.98 ns); 504 DRC errors from 3 nets routed through SRAM 1; fix 4 blocks routing over the SRAM bodies |
| LibreLane, run 12 (local, fix 4) | **harden passes at 50 MHz**: slow corner +1.25 ns, 0 routing DRC errors, LVS clean (IR-drop check skipped locally, TT issue #1) |
| LibreLane, run 13 (local, 60 MHz trial) | slow corner -3.76 ns, typical corner +3.86 ns; sign-off stays at 50 MHz |
| Jump-condition test (X / Y change, then each JMP condition at once) | pass; a deliberately broken precomputed flag is caught |
| RX FIFO full + host read + engine push in one cycle | pass; the old same-cycle credit is caught |

## How to run

Requires Python 3.9+, Icarus Verilog and cocotb (Linux or WSL).

```bash
python3 model/test_model.py                       # model + assembler
python3 model/test_protocols.py                   # v1 protocol suite on the model
python3 model/test_new_protocols.py               # USB full speed, CRC-32 frames
python3 host/test_host.py                         # host driver on the model
cd verif && make                                  # RTL vs model lockstep
cd ../test && make                                # full chip through SPI (RTL)
cd .. && python3 verif/coverage.py                # functional coverage report
python3 verif/mutate.py                           # mutation testing report
bash formal/run.sh                                # formal checks (needs yosys)
make TESTCASE=test_random_lockstep SEEDS=20 CYCLES=4000
python3 model/asm.py programs/uart_tx.asm         # assemble a program
```

## Repository layout

| Path | Contents |
|---|---|
| `src/` | RTL: `project.v` (top), `cham_host_spi.v`, `cham_core.v`, `cham_engine.v`, `cham_imem.v` (SRAM wrapper), `cham_rdmux.v`, `sram_bb.v`; `config.json`, `pdn_cfg.tcl` |
| `test/` | Tiny Tapeout full-chip tests through SPI (RTL and gate level), IHP SRAM model |
| `librelane_plugin_sram_pdn.py`, `odb_stripes.py` | LibreLane step that powers the SRAM macros |
| `model/` | `asm.py` assembler, `sim.py` cycle-accurate golden model, self-tests, `protocols.py` reference devices, `test_protocols.py` v1 protocol suite |
| `host/` | `chameleon.py` host driver (SPI bursts; model and silicon transports), `drivers.py` UART / SPI / I2C / USB full speed / CRC-32 frame drivers, tests |
| `programs/` | protocol programs (assembly) |
| `tools/` | `check_sram_band.py`: SRAM LEF obstruction band vs real GDS Metal4 (IR-drop analysis) |
| `verif/` | lockstep testbench (cocotb), `stimulus.py` random stimulus, `coverage.py`, `mutate.py` and their reports; `sram_model/` IHP SRAM behavioral model (Apache-2.0, IHP PDK Authors) |
| `formal/` | `run.sh` formal checks (Yosys SAT), `sram_formal.v` SRAM model for formal |
| `docs/` | `spec.md` specification, `verification.md` verification write-up, `ai_usage.md` use of AI, `info.md` datasheet page |

## Tiny Tapeout

- [What is Tiny Tapeout?](https://tinytapeout.com)
- [FAQ](https://tinytapeout.com/faq/)
- [Build your design locally](https://www.tinytapeout.com/guides/local-hardening/)

## Credits

- IHP SG13G2 open PDK: SRAM macro and its behavioral model (Apache-2.0).
- SRAM power step (`odb_stripes.py`, `librelane_plugin_sram_pdn.py`, `src/pdn_cfg.tcl`): unchanged
  copies from the [Tiny Tapeout IHP CMOS5L SRAM example](https://github.com/TinyTapeout/ttihp-cmos5l-sram-example),
  based on Ken Pettit's design, Apache-2.0.
- Built with the [Tiny Tapeout](https://tinytapeout.com) IHP template and LibreLane flow.

Author: Hashin Israq - Apache-2.0.
