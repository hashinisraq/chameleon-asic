; USB low-speed receiver using the hardware line coder: NRZI decoding and destuffing.
; The idle J after EOP gives six 1s without a stuff bit: the line coder reports a stuff
; error, drops the partial byte and restarts the program at WRAP_BOTTOM.
; 8 ticks per bit: CLKDIV = f_clk / 12 MHz. Pins: D+ = IN_BASE.
; Config: LINECODE 2 (NRZI), STUFF_N 6, IN_SHR 1, AUTOPUSH 1, PUSH_THRESH 8.
; RX words: [15:8] = one byte (SYNC 0x80 first, then PID, data, CRC16),
;           0xFFFF = end of packet (also once at start).
; Timing comes from the SYNC edge only (no per-bit re-sync); fine for a crystal-timed
; link over one packet.
.wrap_target
    mov   isr, ~null
    push  noblock                 ; 0xFFFF marker
    wait  1 pin 0                 ; SYNC starts with K (D+ high)
    lc    reset 0                 ; the line was J
    nop                [1]        ; to the middle of the first bit
bit:
    in    pins, 1      [6]        ; NRZI bit, stuff bits dropped, byte pushed every 8
    jmp   bit
.wrap
