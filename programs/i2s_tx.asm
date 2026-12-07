; I2S transmitter, 16-bit stereo (Philips format: WS changes one BCLK before the MSB).
; BCLK = tick / 2. Words alternate: a dummy word first (receivers lock on the first WS edge),
; then left, right, left, right, ... (WS = 0 left, 1 right, as in the I2S specification).
; Pins: SD = OUT_BASE (OUT_COUNT 1), BCLK = SIDE_BASE, WS = SIDE_BASE + 1 (SIDE_COUNT 2).
; Config: OUT_SHR 0 (MSB first), AUTOPULL 1, PULL_THRESH 16.
.side_set 2                       ; side value: bit 0 = BCLK, bit 1 = WS
    set   x, 14         side 3
.wrap_target
right:
    out   pins, 1       side 2
    jmp   x--, right    side 3
    out   pins, 1       side 0    ; last bit of the right word, WS already low
    set   x, 14         side 1
left:
    out   pins, 1       side 0
    jmp   x--, left     side 1
    out   pins, 1       side 2    ; last bit of the left word, WS already high
    set   x, 14         side 3
.wrap
