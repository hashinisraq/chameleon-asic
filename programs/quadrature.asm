; Quadrature encoder interface: pushes the new (B, A) state on every change; the host counts
; (+1 / -1 per valid step, illegal 2-step jumps detectable). 5 ticks per poll.
; Pins: A = IN_BASE, B = IN_BASE + 1. Config: IN_SHR 0.
; RX words: [1:0] = (B << 1) | A after each change.
    mov   isr, null
    in    pins, 2
    mov   y, isr                  ; last state
    mov   isr, null
.wrap_target
poll:
    in    pins, 2
    mov   x, isr
    jmp   x!=y, change
    mov   isr, null
    jmp   poll
change:
    mov   y, x
    push  noblock                 ; ISR = new state; push clears it
.wrap
