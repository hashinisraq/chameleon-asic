; Microwire controller (93Cxx serial EEPROMs, some ADCs): like SPI mode 0 but chip select
; is active HIGH. MSB first; one byte in, one byte out per TX word.
; TX word: [15:8] byte to send, [0] 1 = last byte (drop CS after it). RX word: [7:0].
; Leading zeros before the start bit are ignored by Microwire devices, so commands can be
; padded to whole bytes.
; Pins: SK = SIDE_BASE, SI = OUT_BASE (OUT_COUNT 1), SO = IN_BASE, CS = SET_BASE (1).
; Config: OUT_SHR 0, IN_SHR 0. SK = tick / 4.
.side_set 1 opt
    set   pins, 0                  ; CS idle LOW
.wrap_target
next:
    pull  block        side 0
    set   pins, 1                  ; CS high
    set   x, 7
bitloop:
    out   pins, 1      side 0 [1]
    in    pins, 1      side 1
    jmp   x--, bitloop
    push  block        side 0
    out   null, 7
    out   y, 1
    jmp   !y, next
    set   pins, 0                  ; CS low after the last byte
.wrap
