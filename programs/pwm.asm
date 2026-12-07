; PWM / servo / pulse generator: each period takes two TX words, high time then low time,
; in ticks. High = H + 2 ticks, low = L + 6 ticks for words H, L (loop overhead).
; Example, hobby servo at tick = 1 us (CLKDIV = f_clk / 1 MHz): 20 ms period, 1.5 ms pulse
; -> H = 1498, L = 18494.
; Pin: OUT = SET_BASE (SET_COUNT 1).
.wrap_target
    pull  block
    mov   x, osr                  ; high ticks - 2
    pull  block
    mov   y, osr                  ; low ticks - 6
    set   pins, 1
high:
    jmp   x--, high
    set   pins, 0
low:
    jmp   y--, low
.wrap
