; DCC (NMRA S-9.1 / S-9.2) command station output for model railways, Chameleon only.
; A 1 is two halves of 60 us (spec 55-61), a 0 two halves of 100 us (spec 95-9900); the two
; pins drive an H-bridge in opposite phase. Tick = 4 us (CLKDIV 200 at 50 MHz): halves of
; 15 and 25 ticks. Every bit spends 5 ticks of its predecessor's second half deciding.
; Pins: SET_BASE = rail A, next pin = rail B (SET_COUNT 2).
; Config: OUT_SHR 1, AUTOPULL 1, PULL_THRESH 32. TX: the packet bits in order, LSB first
; (preamble ones, 0, address, 0, data, 0, error byte, 1), packed into 32-bit words;
; host/drivers.py DccTx builds packets. When the FIFO is empty at a bit boundary the
; output sends 1 bits (an idle preamble keeps the track powered and decoders in sync).
; Pad a packet's last word with 1 bits.
.wrap_target
top:
    jmp   !osre, more             ; bits left in OSR: the packet goes on
    mov   x, status               ; FIFO empty -> all ones
    jmp   !x, data
    nop                [1]        ; same 5 decision ticks on every path
    set   pins, 1      [14]       ; idle 1
    set   pins, 2      [8]
    jmp   top
more:
    nop                [1]
data:
    out   y, 1
    jmp   !y, zero
    set   pins, 1      [14]       ; 1: 15 + (9 + 1 + 5) ticks
    set   pins, 2      [8]
    jmp   top
zero:
    set   pins, 1      [24]       ; 0: 25 + (20 + 5) ticks
    set   pins, 2      [19]
.wrap
