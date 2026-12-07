; CAN bus monitor with hardware destuffing (listen-only). The line coder removes stuff
; bits; the end of frame (six recessive bits) is a stuff error, which drops the partial
; byte and restarts the program at WRAP_BOTTOM. Compare can_rx.asm (raw stuffed bits).
; Bit = 10 ticks, sample at 70 % (CLKDIV 6 = 500 kbit/s at 30 MHz). Pin: RXD = IN_BASE.
; Config: LINECODE 1 (NRZ), STUFF_N 5, STUFF_ANY 1, IN_SHR 1, AUTOPUSH 1, PUSH_THRESH 8.
; RX words: [15:8] = 8 destuffed bits in time order (bit 8 first): SOF, ID, ..., CRC;
;           0xFFFF = end of frame (also once at start).
.wrap_target
    mov   isr, ~null
    push  noblock                 ; 0xFFFF marker
    wait  0 pin 0                 ; SOF: hard sync
    lc    reset 1                 ; bus was recessive
    nop                [4]        ; to the sample point
bit:
    in    pins, 1      [8]        ; destuffed bit
    jmp   bit
.wrap
