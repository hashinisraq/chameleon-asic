; Framed serial transmitter with a hardware CRC-32 trailer, Chameleon only.
; Clocked serial (SPI mode 0 style): DATA changes on the falling edge of CLK, FRAME is high
; for the whole frame. Bits LSB first; the trailer is the IEEE 802.3 / zlib CRC-32 of the
; payload, sent as 4 bytes little endian (same as the Ethernet FCS), computed by the CRC
; unit while the payload goes out.
; Pins: DATA = OUT_BASE, CLK = SIDE_BASE (SIDE_COUNT 1), FRAME = SET_BASE (SET_COUNT 1).
; Config: OUT_SHR 1, AUTOPULL 1, PULL_THRESH 32, CRC_POLY 0x04C11DB7, CRC_INIT 0xFFFFFFFF,
; CRC_WIDTH 32. 4 ticks per bit, any CLKDIV >= 1.
; TX words: payload bit count minus 1, then the payload packed LSB first (32-bit words).
.side_set 1
    set   pins, 0      side 0
.wrap_target
    pull  block        side 0
    out   x, 32        side 0
    crc   reset        side 0
    crc   on           side 0
    set   pins, 1      side 0     ; FRAME
bit:
    out   pins, 1      side 0 [1]
    jmp   x--, bit     side 1 [1]
    crc   off          side 0
    mov   y, ~crc      side 0     ; register complemented ...
    mov   osr, ::y     side 0     ; ... and bit reversed: sent LSB first = x^31 first
    set   y, 31        side 0
fcs:
    out   pins, 1      side 0 [1]
    jmp   y--, fcs     side 1 [1]
    set   pins, 0      side 0 [3]
.wrap
