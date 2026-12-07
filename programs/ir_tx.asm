; IR transmitter (NEC and any mark/space protocol), 38 kHz carrier at 1/3 duty on the SET pin.
; One carrier cycle = 9 ticks: CLKDIV = f_clk / (9 x 38 kHz) (30 MHz: 87.72).
; TX word: [15] 1 = mark (carrier on), 0 = space; [14:0] length in carrier cycles - 1.
; NEC frame: mark 342, space 171, 32 bits (mark 21 + space 21 for '0' / 64 for '1'), mark 21.
; Config: SET_BASE = IR LED pin (SET_COUNT 1), OUT_SHR = 1.
.wrap_target
next:
    pull  block
    out   x, 15                ; length
    out   y, 1                 ; mark / space
    jmp   !y, space
mark:
    set   pins, 1      [2]     ; carrier high 3 ticks
    set   pins, 0      [4]     ; carrier low  5 ticks
    jmp   x--, mark            ; 9 ticks per cycle
    jmp   next
space:
    jmp   x--, space   [8]     ; 9 ticks per cycle, pin low
.wrap
