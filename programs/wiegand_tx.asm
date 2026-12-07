; Wiegand transmitter (access-control readers): each bit is a low pulse on D0 (bit 0) or D1
; (bit 1), lines idle high. Tick = 10 us (CLKDIV = f_clk / 100 kHz): 50 us pulse, 2 ms
; bit period.
; Pins: D0 = SET_BASE, D1 = SET_BASE + 1 (SET_COUNT 2). Config: OUT_SHR 0, AUTOPULL 1,
; PULL_THRESH 16.
; TX words: header = number of bits - 1, then the bits MSB first, 16 per word (26-bit
; format: even parity, 8-bit facility, 16-bit card, odd parity; built by the host).
    set   pins, 3                 ; both lines high
.wrap_target
    pull  block                   ; header (drops unused bits of the last frame)
    out   x, 16
bit:
    out   y, 1
    jmp   !y, zero
    set   pins, 1      [4]        ; D1 low 50 us: bit 1
    jmp   gap
zero:
    set   pins, 2      [4]        ; D0 low 50 us: bit 0
gap:
    set   pins, 3      [31]       ; lines high for the rest of the 2 ms bit
    set   y, 4
wait:
    jmp   y--, wait    [31]
    jmp   x--, bit
.wrap
