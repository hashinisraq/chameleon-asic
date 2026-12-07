; LIN master: break + delimiter, then UART bytes 8N1 LSB first (sync 0x55, protected ID,
; data, checksum - the host builds the frame, including PID parity and the checksum).
; 8 ticks per bit: CLKDIV = f_clk / (8 x baud) (19200 baud at 30 MHz: 195.3125).
; Pins: TX = OUT_BASE = SET_BASE (counts 1) to a LIN transceiver. Config: OUT_SHR 1.
; TX words: [8:1] byte, [0] 1 = send BREAK + delimiter first (header start).
    set   pins, 1                 ; recessive
.wrap_target
    pull  block
    out   y, 1
    jmp   !y, byte
    set   pins, 0      [31]       ; BREAK: 13 bits dominant (104 ticks)
    nop                [31]
    nop                [31]
    nop                [7]
    set   pins, 1      [7]        ; break delimiter: 1 bit
byte:
    set   pins, 0      [6]        ; start bit
    set   x, 7
bits:
    out   pins, 1      [6]
    jmp   x--, bits               ; 8 ticks per bit
    set   pins, 1      [7]        ; stop bit
.wrap
