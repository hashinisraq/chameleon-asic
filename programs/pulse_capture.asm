; Pulse-length capture (IR receiver output, any pulse-width protocol, simple logic analysis).
; Measures how long the input stays low, then high, alternately; starts at the first falling edge.
; RX words: low, high, low, high, ... durations in units of 2 ticks.
; Config: IN_BASE = JMP_PIN = input pin. CLKDIV sets the resolution (2 x CLKDIV clocks).
    wait  1 pin 0
    wait  0 pin 0
.wrap_target
    mov   x, ~null
low:
    jmp   pin, lowend
    jmp   x--, low
lowend:
    mov   isr, ~x              ; count = 0xFFFF - x
    push  noblock
    mov   x, ~null
high:
    jmp   pin, hicont
    jmp   hiend
hicont:
    jmp   x--, high
hiend:
    mov   isr, ~x
    push  noblock
.wrap
