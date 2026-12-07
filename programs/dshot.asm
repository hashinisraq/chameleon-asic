; DShot ESC protocol (drones): 16-bit frames (11-bit throttle, telemetry bit, 4-bit CRC
; built by the host), MSB first. 16 ticks per bit: 1 = 12 high + 4 low, 0 = 6 high + 10 low.
; DShot600: bit 1.67 us -> CLKDIV = f_clk / 9.6 MHz (30 MHz: 3.125).
; Pin: OUT = SET_BASE (SET_COUNT 1). Config: OUT_SHR 0, AUTOPULL 1, PULL_THRESH 16.
; The line idles low between frames (the engine waits in OUT for the next word).
    out   x, 1                    ; first bit
.wrap_target
bit:
    set   pins, 1      [4]        ; 5 ticks high
    jmp   !x, zero                ; 6
    nop                [5]        ; 1: 12 ticks high
    set   pins, 0      [1]        ;    2 low
    out   x, 1                    ;    1 low (next bit)
    jmp   bit                     ;    1 low
zero:
    set   pins, 0      [8]        ; 0: 6 high, 9 low
    out   x, 1                    ;    + 1 low
.wrap
