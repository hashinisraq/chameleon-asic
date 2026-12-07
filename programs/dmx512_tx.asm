; DMX512-A transmitter: BREAK, MARK-AFTER-BREAK, then slots (start code + up to 512 levels)
; at 250 kbit/s, 8N2, LSB first. A packet starts when the TX FIFO fills after idle and ends
; when it runs empty (the line then marks).
; Tick = 1 us: CLKDIV = f_clk / 1 MHz (30 MHz: 30). 4 ticks per bit.
; Pins: TX = OUT_BASE = SET_BASE (counts 1). Config: OUT_SHR 1.
; TX words: one slot value each (first one is the start code, 0 for dimmer data).
    set   pins, 1                 ; idle: mark
idle:
    mov   x, status
    jmp   !x, brk
    jmp   idle
brk:
    set   pins, 0      [31]       ; BREAK: 96 us (>= 92 us)
    nop                [31]
    nop                [31]
    set   pins, 1      [11]       ; MARK AFTER BREAK: 12 us
slot:
    pull  block
    set   pins, 0      [2]        ; start bit (3 + set x = 4 ticks)
    set   x, 7
bits:
    out   pins, 1      [2]
    jmp   x--, bits               ; 4 ticks per bit
    set   pins, 1      [7]        ; 2 stop bits
    mov   x, status
    jmp   !x, slot                ; next slot
    jmp   idle
