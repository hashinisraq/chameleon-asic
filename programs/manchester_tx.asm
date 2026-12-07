; Manchester encoder (IEEE 802.3 convention: '0' = high->low, '1' = low->high), LSB first.
; Half bit = 8 ticks: bit rate = f_clk / (16 x CLKDIV) (30 MHz, CLKDIV 1: 1.875 Mbit/s).
; Config: SIDE_BASE = TX, AUTOPULL = 1, PULL_THRESH = 8, OUT_SHR = 1 (one byte per word).
; Send a preamble (0x55 ...) so a receiver can lock on mid-bit edges.
.side_set 1 opt
.wrap_target
bit:
    out   x, 1
    jmp   !x, zero
one:
    nop         side 0 [7]     ; first half low
    jmp   bit   side 1 [5]     ; second half high (+2 ticks of the next out/jmp)
zero:
    nop         side 1 [7]     ; first half high
    jmp   bit   side 0 [5]     ; second half low
.wrap
