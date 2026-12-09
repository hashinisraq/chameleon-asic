; HD44780 character LCD in 4-bit mode (16x2, 20x4 modules), Chameleon only. Each TX word is
; one byte: the high nibble, then the low nibble, each latched by an E pulse, then the
; instruction's execution wait (40 us, or 1.6 ms for clear / home). One tick = 1 us
; (CLKDIV 50 at 50 MHz).
; Pins: OUT_BASE = D4, +1 D5, +2 D6, +3 D7, +4 RS (OUT_COUNT 5); E = SIDE_BASE (SIDE_COUNT 1).
; R/W tied low on the module.
; Config: OUT_SHR 1. TX word (host/drivers.py Hd44780 builds it): [3:0] high nibble,
; [4] RS, [8:5] low nibble, [9] RS, [10] 1 = high nibble only (the 8-bit-mode writes of the
; power-on init), [11] 1 = long wait (clear / home).
.side_set 1
.wrap_target
    pull  block        side 0
    out   pins, 5      side 0     ; high nibble and RS, E low (setup 1 us)
    nop                side 1     ; E high 1 us
    nop                side 0     ; E falls: the LCD latches (data held 1 us)
    out   pins, 5      side 0     ; low nibble
    out   y, 1         side 0
    jmp   !y, low      side 0
    jmp   pause        side 0     ; high nibble only
low:
    nop                side 1     ; E high for the low nibble
pause:
    out   y, 1         side 0     ; E falls: low nibble latched
    set   x, 40        side 0
    jmp   !y, wait     side 0
    set   x, 1600      side 0
wait:
    jmp   x--, wait    side 0     ; execution time: 40 us or 1.6 ms
.wrap
