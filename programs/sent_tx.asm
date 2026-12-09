; SENT (SAE J2716) sensor transmitter, Chameleon only: calibration pulse, status nibble,
; six data nibbles, CRC-4 from the CRC unit, pause pulse. One tick = one SENT clock tick
; (3 us: CLKDIV 150 at 50 MHz). Every pulse starts with 5 ticks low; a nibble of value v
; lasts 12 + v ticks, the calibration pulse 56, the pause pulse at least 13 (it stretches
; while the host has no next frame).
; Pin: SENT = SET_BASE (SET_COUNT 1), open collector or push-pull.
; Config: OUT_SHR 0 (MSB first), CRC_POLY 0xD (x^4 + x^3 + x^2 + 1), CRC_WIDTH 4,
; CRC_INIT 0x3 (the J2716 seed 0101 times x^4 mod the polynomial: the CRC unit absorbs bits
; directly, which gives the check nibble of the standard's table method with the zero nibble).
; TX word: [31:28] status, [27:4] data nibbles 1-6, [3:0] unused.
    set   pins, 1
.wrap_target
    pull  block                   ; in the pause pulse: waits here while there is no frame
    set   pins, 0      [4]        ; calibration pulse: 5 + 32 + 1 + 1 + 17 = 56
    set   pins, 1      [31]
    crc   reset
    out   y, 4                    ; status nibble (not in the CRC)
    set   x, 4         [16]
    set   pins, 0      [4]        ; status pulse
    set   pins, 1      [3]
st: jmp   y--, st                 ; v + 1 ticks
    crc   on
    out   y, 4                    ; data nibble 1
data:                             ; data nibbles 1-5: 5 + 4 + (v + 1) + 2 = 12 + v
    set   pins, 0      [4]
    set   pins, 1      [3]
dw: jmp   y--, dw
    out   y, 4                    ; next nibble (into the CRC)
    jmp   x--, data
    set   pins, 0      [4]        ; data nibble 6
    set   pins, 1      [3]
d6: jmp   y--, d6
    crc   off
    mov   y, crc
    set   pins, 0      [4]        ; CRC nibble
    set   pins, 1      [3]
cw: jmp   y--, cw
    nop                [1]
    set   pins, 0      [4]        ; pause pulse (>= 13 ticks)
    set   pins, 1      [6]
.wrap
