<!---
This file is used to generate the project datasheet.
-->

## How it works

Chameleon is a reprogrammable protocol engine. Instead of fixed UART / SPI / I2C blocks it
has **3 programmable pin engines**. A protocol is a small program (up to 512 32-bit
instructions per engine, stored in an IHP SRAM macro) plus a few configuration registers.
A host loads them over SPI; each engine then drives and samples its pins with cycle-exact
timing, all three at the same time.

Each engine has: a fractional clock divider, a 32-bit OSR / ISR / X / Y, 4-deep TX and RX
FIFOs with autopull / autopush, side-set and delay on every instruction, a CRC unit (any
polynomial, 1-32 bits), a line coder (NRZ, NRZI, Manchester, bit stuffing) and 8 shared
flags. The instruction set has 8 opcodes: JMP, WAIT, IN, OUT, PUSH/PULL, MOV, SET, system.
The full specification is `docs/spec.md` in the repository.

Engine pins: P0-P4 are inputs (ui[7:3]), P5-P11 outputs (uo[6:0]), P12-P19 bidirectional
(uio[7:0], output enable per pin under program control, open drain possible).

## How to test

Connect an SPI host (mode 0, MSB first, SCK at most clk/8) to HOST_SCK, HOST_CS_N,
HOST_MOSI, HOST_MISO. A frame is a 16-bit header `[15:12] CMD, [11:9] engine, [8:0] address`
followed by any number of 32-bit data words while CS_N is low (a burst). Commands:
1 write program word, 2 write config register, 3 write TX FIFO, 4 read RX FIFO,
5 read status, 6 control (enable / restart engines), 7 execute one instruction,
8 single-step, 9 read debug registers. The address auto-increments for program, config
and debug bursts.

Example, UART transmit at 115200 baud from engine 0 on uo[0]: write the 4-instruction
`uart_tx.asm` program in one burst, write the config registers in one burst, enable
engine 0, then write bytes to its TX FIFO. The repository has the assembler, a cycle-exact
model and Python host code.

## External hardware

Any SPI host, for example the RP2350 on the Tiny Tapeout demo board. The protocol pins
connect to whatever device is being emulated or talked to.
