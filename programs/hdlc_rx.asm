; HDLC / SDLC receiver: zero deletion by the line coder; a flag (six 1s) is a stuff
; error, which drops the partial byte and restarts the program at WRAP_BOTTOM.
; 8 ticks per bit. Pin: RXD = IN_BASE.
; Config: LINECODE 1 (NRZ), STUFF_N 5, IN_SHR 1, AUTOPUSH 1, PUSH_THRESH 8.
; RX words: [15:8] = a byte (address, control, information, FCS),
;           0xFFFF = flag or abort seen (frame boundary; repeated for idle flags).
.wrap_target
    mov   isr, ~null
    push  noblock                 ; 0xFFFF marker
    wait  0 pin 0                 ; a 0: last bit of a flag (or first of an opening flag)
    lc    reset 0
    nop                [8]        ; skip that 0, to the middle of the next bit
bit:
    in    pins, 1      [6]
    jmp   bit
.wrap
