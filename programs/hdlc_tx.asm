; HDLC / SDLC transmitter: flags, zero insertion after five 1s (line coder), mark idle.
; 8 ticks per bit: CLKDIV = f_clk / (8 x bitrate). Pin: TXD = OUT_BASE = SET_BASE.
; Config: LINECODE 1 (NRZ; 2 for NRZI), STUFF_N 5, OUT_SHR 1, AUTOPULL 1, PULL_THRESH 8.
; TX words: frame bytes LSB first (address, control, information, FCS from the host).
; Flags (0x7E) are sent with SET, so they are never stuffed. The frame ends when the
; FIFO is empty at a byte boundary.
    set   pins, 1                 ; idle: marking
idle:
    mov   x, status
    jmp   !x, frame
    jmp   idle
frame:
    set   pins, 0      [7]        ; opening flag 0x7E, LSB first: 0
    set   pins, 1      [31]       ; 1 1 1 1
    set   pins, 1      [15]       ; 1 1
    set   pins, 0      [6]        ; 0
    lc    reset 0                 ; zero-insertion counter starts at the first data bit
bit:
    out   pins, 1      [4]        ; data bit or inserted 0
    jmp   !osre, more
    mov   x, status
    jmp   !x, bit
    set   pins, 0      [7]        ; closing flag
    set   pins, 1      [31]
    set   pins, 1      [15]
    set   pins, 0      [7]
    set   pins, 1                 ; back to marking
    jmp   idle
more:
    nop
    jmp   bit
