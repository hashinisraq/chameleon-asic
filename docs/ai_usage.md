# Use of AI in this project

The competition asks for a description of how AI was used. This file gives one.

## Who did what

Chameleon was built by Hashin Israq with **Claude (Anthropic)** as an AI assistant
throughout. The work was a conversation: the assistant proposed designs, wrote code and
documents, and analysed tool output; Hashin made the decisions, ran every tool on his
own machine or on GitHub, and reviewed, committed and pushed every change.

| Area | AI | Human |
|---|---|---|
| Architecture (3 engines, 256 x 32 SRAM per engine, 32-bit ISA, SPI bursts) | proposed options and trade-offs | set the goals (3 engines, more words, higher clock than other entries, not a copy of them) and chose |
| RTL (`src/`) | wrote it | reviewed, ran lint and simulation |
| Golden model, assembler, protocol programs, reference decoders | wrote them | reviewed, ran them |
| Tests, coverage, mutation and formal scripts | wrote them | ran them locally |
| Physical design (LibreLane config, fixes after each run) | read the run logs and reports, proposed the next change | ran every hardening run (WSL, Docker) and the GitHub runs, chose what to commit |
| Sign-off decisions | recommended | decided: 50 MHz sign-off, no disabled checks in the repository, IR drop reported to Tiny Tapeout instead of worked around |
| Issue report and Discord post to Tiny Tapeout | drafted, and found the LEF / GDS mismatch with `tools/check_sram_band.py` | checked and posted |
| Documentation | drafted | reviewed |

## How AI output was checked

AI-written code can be wrong in ways that look plausible, and the same assistant wrote
both the RTL and the golden model. The verification was designed with that in mind
(`docs/verification.md`):

- protocol behaviour is checked by decoders and reference devices written from the
  protocol specifications, by `zlib` for CRC-32, and by the 44 tests of the earlier v1
  chip;
- the RTL is compared with the model on every clock, so a mismatch shows up at the clock
  where it happens, not just in final results;
- mutation testing measures whether the tests catch real bugs; two surviving mutants led
  to two new tests;
- formal properties prove the SPI port's framing for every input sequence;
- physical results come only from the real tools (OpenROAD, Netgen, KLayout in
  LibreLane), never from the assistant's estimates.

## AI mistakes caught along the way

Mistakes were made, and they are part of the honest record:

- The assistant reported "+8.4 ns setup slack" from a report that was not sign-off
  timing; the next run showed a negative slack.
- It proposed narrowing pins in the SRAM LEF to pass a check. Hashin pointed to the
  competition FAQ (do not edit only the LEF), and the change was withdrawn.
- It added placement blockages beside the SRAMs (run 10). They crowded the cells and
  routing failed, so they were removed in the next fix.
- Early test programs had logic errors. The golden model's traces exposed them before
  they reached the RTL tests.
- A first-pass random test spent most of its time stuck in WAIT instructions. The
  coverage measurement showed this, and the stimulus was fixed.

Each one was caught by a tool result, a test or the human, not by trusting the
assistant.

## Tools

- Claude (Anthropic), in the Claude app, with a code-execution sandbox for running the
  model, simulations, formal checks and mutation runs while writing the code.
- No AI was used inside the chip or the flow: LibreLane, OpenROAD, Yosys, Netgen, KLayout,
  Icarus Verilog, Verilator and cocotb are standard open-source tools.
