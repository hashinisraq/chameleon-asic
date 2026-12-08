; Modbus RTU transmitter, 8N2, with the CRC-16 computed by the CRC unit and appended by the
; engine: the host sends only address, function and data.
; CRC unit: POLY 0x8005, INIT 0xFFFF, WIDTH 16, snooping OUT. Fed LSB first, the register
; holds the bit-reversed Modbus CRC, so `mov osr, ::crc` gives the CRC to send (low byte
; first, LSB first). A frame ends when the TX FIFO is empty after a byte.
; 8 ticks per bit: CLKDIV = f_clk / (8 x baud). Pins: TX = OUT_BASE = SET_BASE.
; Config: OUT_SHR 1, CRC_POLY 0x8005, CRC_INIT 0xFFFF, CRC_WIDTH 16.
    set   pins, 1
idle:
    mov   x, status
    jmp   !x, frame
    jmp   idle
frame:
    crc   reset
    crc   on
next:
    pull  block
    set   pins, 0      [6]        ; start bit
    set   x, 7
bits:
    out   pins, 1      [6]        ; data bit (fed to the CRC)
    jmp   x--, bits
    set   pins, 1      [14]       ; 2 stop bits
    mov   x, status
    jmp   !x, next                ; more bytes in this frame
    crc   off
    mov   osr, ::crc              ; CRC reversed: in OSR[31:16] on the 32-bit Chameleon
    out   null, 16                ; drop the 16 zero bits (Chameleon port, not in v1)
    set   y, 1
cbyte:
    set   pins, 0      [6]
    set   x, 7
cbits:
    out   pins, 1      [6]
    jmp   x--, cbits
    set   pins, 1      [14]
    jmp   y--, cbyte              ; low byte, then high byte
    jmp   idle
