; DALI forward frame transmitter (IEC 62386): start bit, 16 bits (address, command) MSB
; first, bi-phase coded by the line coder (1 = low then high), stop bits = idle high.
; 1200 bit/s; 8 ticks per half bit: CLKDIV = f_clk / 19200 (30 MHz: 1562.5).
; Pin: TX = OUT_BASE = SET_BASE (to a DALI interface). Config: LINECODE 3 (Manchester),
; OUT_SHR 0. TX words: one 16-bit forward frame each.
    set   pins, 1                 ; idle high
.wrap_target
    pull  block
    set   pins, 0      [7]        ; start bit (a 1): low half
    set   pins, 1      [6]        ;                  high half (7 + set x)
    set   x, 31                   ; 32 half bits
half:
    out   pins, 1      [6]        ; line coder: first OUT = ~bit, second OUT = bit
    jmp   x--, half
    set   pins, 1      [31]       ; stop: idle high >= 2 bits
.wrap
