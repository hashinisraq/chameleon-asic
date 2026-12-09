; ARINC 429 transmitter (avionics), Chameleon only: one 32-bit FIFO word = one ARINC word.
; Bipolar return-to-zero on two pins: for a 1, A is high for the first half bit, for a 0, B
; is; both are low (null) for the second half and between words (gap >= 4 bit times).
; 8 ticks per bit: high speed 100 kbit/s -> tick 800 kHz (CLKDIV 62.5 at 50 MHz),
; low speed 12.5 kbit/s -> CLKDIV 500. The line driver (e.g. HI-3585) goes on A and B.
; Pins: A = OUT_BASE = SET_BASE, B = next pin (LC_DIFF drives it inverted), SET_COUNT 2.
; Config: LINECODE 1 (NRZ), LC_DIFF 1, OUT_SHR 1. TX word: the 32 bits in transmission
; order, bit 0 first: label bits 8..1 (label MSB first), then bits 9..32 (SDI, data, SSM,
; odd parity). host/drivers.py Arinc429Tx builds it from label / SDI / data / SSM.
    set   pins, 0                 ; null
.wrap_target
    pull  block
    set   x, 31
bit:
    out   pins, 1      [3]        ; first half bit: A for a 1, B for a 0
    set   pins, 0      [2]        ; second half: null
    jmp   x--, bit                ; 8 ticks per bit
    nop                [31]       ; gap: 4 bit times
.wrap
