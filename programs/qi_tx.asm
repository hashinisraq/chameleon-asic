; Qi (WPC) power receiver to transmitter communication, Chameleon only: differential
; bi-phase (biphase mark) at 2 kbit/s on the load-modulation switch. Every bit starts with
; a transition, a 1 has another one in the middle. 4 ticks per half bit: tick 62.5 us
; (CLKDIV 3125 at 50 MHz). Between packets the switch holds its level (no modulation).
; Pin: MOD = OUT_BASE (OUT_COUNT 1).
; Config: OUT_SHR 1, AUTOPULL 1, PULL_THRESH 32. TX: bit count - 1, then the packet bits
; LSB first (preamble ones, then 11-bit bytes: start 0, 8 data bits LSB first, odd
; parity, stop 1; header, message, XOR checksum); host/drivers.py QiTx builds packets.
; ISR holds the line level, X counts bits, Y is the bit being sent.
    mov   isr, null
.wrap_target
    pull  block
    out   x, 32
bit:
    out   y, 1
    mov   isr, ~isr               ; every bit starts with a transition
    mov   pins, isr               ; t0: bit boundary
    jmp   !y, zero                ; t1
    mov   isr, ~isr    [1]        ; t2-3: a 1 toggles again in the middle
mid:
    mov   pins, isr               ; t4: middle (no change for a 0)
    jmp   x--, bit                ; t5; out, mov, mov pins at t6-8: next boundary at t8
.wrap
zero:
    jmp   mid          [1]        ; t2-3
