# Chameleon: Programmable Protocol Engine

A reprogrammable protocol engine for the
[Jane Street protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/),
on [Tiny Tapeout](https://tinytapeout.com) (IHP SG13CMOS5L, 8x4 tiles). A HYMUX project.

Instead of fixed UART / SPI / I2C blocks, Chameleon has **3 programmable pin engines**. A
protocol is a program, loaded over SPI, so the chip can learn protocols after it is made.

- **3 engines** running different protocols at the same time, cycle-exact timing
- **512 x 32-bit program memory per engine** (IHP SRAM macro), fetched with no bubble
- 32-bit instructions: 8 opcodes, 5-bit delay, up to 3 side-set pins, 16-bit immediates
- 32-bit datapath, CRC unit 1-32 bits (CRC-32 / Ethernet), line coder (NRZ, NRZI,
  Manchester, bit stuffing), cross-engine flags, debug port
- Second generation of [tt-protocol-emulator](https://github.com/hashinisraq/tt-protocol-emulator):
  all 44 v1 programs reassemble unchanged

Specification: [docs/spec.md](docs/spec.md)

## Status

| Phase | Content | State |
|---|---|---|
| 1 | engine + SRAM fetch, core, golden model, assembler, lockstep verification | done |
| 2 | host SPI port, chip top, SRAM macros in the layout, first GDS | next |
| 3 | deep FIFOs and data buffers in SRAM, line coder and CRC extensions | |
| 4 | protocol programs and tests (v1 set plus USB full speed, 10BASE-T) | |
| 5 | formal, coverage, mutation, sigrok, playground, write-up | |

## Verification (phase 1)

| Check | Result |
|---|---|
| Model and assembler self-tests | 4 of 4 |
| RTL (with the IHP SRAM model) vs golden model, compared every clock | 4 directed tests |
| Random programs over all 512 words, random config, pins and host traffic | 20 seeds x 4,000 cycles (111,220 cycles), 0 mismatches |
| Deliberate fetch bugs (wrong SRAM address, wrong write-through) | both caught |
| Verilator `-Wall` lint | clean |

## How to run

Requires Python 3.9+, Icarus Verilog and cocotb (Linux or WSL).

```bash
python3 model/test_model.py                       # model + assembler
cd verif && make                                  # RTL vs model lockstep
make TESTCASE=test_random_lockstep SEEDS=20 CYCLES=4000
python3 model/asm.py programs/uart_tx.asm         # assemble a program
```

## Repository layout

| Path | Contents |
|---|---|
| `src/` | RTL: `cham_core.v`, `cham_engine.v`, `cham_imem.v` (SRAM macro wrapper) |
| `model/` | `asm.py` assembler, `sim.py` cycle-accurate golden model, self-tests |
| `programs/` | protocol programs (assembly) |
| `verif/` | lockstep testbench (cocotb); `sram_model/` IHP SRAM behavioral model (Apache-2.0, IHP PDK Authors) |
| `docs/` | `spec.md` specification |

## Credits

- IHP SG13G2 open PDK: SRAM macro and its behavioral model (Apache-2.0).
- Built with the [Tiny Tapeout](https://tinytapeout.com) IHP template and LibreLane flow.

Author: Hashin Israq - Apache-2.0.
