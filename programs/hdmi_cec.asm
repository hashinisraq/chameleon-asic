; HDMI-CEC initiator (TV and set-top box control), Chameleon only: one open-drain line,
; start bit, then blocks of 8 data bits (MSB first), EOM and an ACK slot in which this
; engine releases the line after 0.6 ms and reads it at 1.05 ms (a follower holds it low
; to 1.5 ms to acknowledge). One tick = 50 us (CLKDIV 2500 at 50 MHz): start bit 3.7 ms low
; of 4.5 ms, a 0 is 1.5 ms low and a 1 0.6 ms low of 2.4 ms. No arbitration (one initiator).
; Pin: CEC = SET_BASE = IN_BASE (SET_COUNT 1), a uio pin with the bus pull-up; driven low
; through its output enable only.
; Config: OUT_SHR 1, IN_SHR 1. TX word per block: [0] 1 = start bit first (first block of a
; message), [8:1] the byte MSB first (bit 1 = byte bit 7), [9] EOM. RX word per block:
; the line at the ACK sample (0 = acknowledged by a directly addressed follower).
    set   pins, 0
    set   pindirs, 0              ; released
.wrap_target
    pull  block
    out   y, 1
    jmp   !y, data
    set   pindirs, 1   [31]       ; start bit: low 74 ticks
    nop                [31]
    nop                [9]
    set   pindirs, 0   [12]       ; high 13 + 3 = 16 ticks
data:
    set   x, 8                    ; 8 data bits and EOM
bit:
    out   y, 1
    jmp   !y, zero
    set   pindirs, 1   [11]       ; 1: low 12 ticks
    set   pindirs, 0   [31]       ; high 32 + 4 = 36
    jmp   next
zero:
    set   pindirs, 1   [29]       ; 0: low 30 ticks
    set   pindirs, 0   [14]       ; high 15 + 3 = 18
next:
    jmp   x--, bit
    nop                [1]        ; (the loop exit is 2 ticks shorter than a loop pass)
    set   pindirs, 1   [11]       ; ACK slot: send a 1 (low 12 ticks) ...
    set   pindirs, 0   [8]
    in    pins, 1                 ; ... read the line at 21 ticks (1.05 ms)
    push  noblock      [19]       ; rest of the 48-tick bit, with the 6 ticks before the next block
.wrap
