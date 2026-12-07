; SMBus controller with hardware PEC (CRC-8, poly 0x07): I2C controller variant.
; The CRC unit snoops the 8 data bits of every byte on SDA (both directions) but not the
; ACK bits, so after the last byte RD_DBG 5 holds the PEC to send (writes), or 0 if the
; received PEC was correct (reads).
; TX word: [15] START/repeated START, [14] STOP, [13] reset the PEC (first byte of a
;          transaction), [12:5] byte (0xFF to read), [4] 9th bit (1 = release, 0 = ACK)
; RX word: [8:1] SDA bits, [0] 9th bit (0 = ACK)
; Config: as i2c_controller.asm plus CRC_POLY = 0x07, CRC_WIDTH = 8, CRC_SNOOP_IN = 1.
.side_set 1 opt pindirs
    crc   on
.wrap_target
next:
    pull  block
    out   x, 1                    ; START flag
    out   y, 1                    ; STOP flag
    jmp   !x, crcflag
    set   pindirs, 2       [7]
    set   pindirs, 0       [7]
    wait  1 gpio 13
    set   pindirs, 1       [7]    ; START
    set   pindirs, 3       [7]
crcflag:
    out   x, 1                    ; PEC reset flag
    jmp   !x, bits
    crc   reset
bits:
    mov   osr, ~osr
    set   x, 7                    ; 8 data bits (seen by the CRC unit)
bitloop:
    out   pindirs, 1  side 1 [7]
    nop               side 0 [2]
    wait  1 gpio 13
    in    pins, 1            [4]
    jmp   x--, bitloop side 1
    out   pindirs, 1  side 1 [7]  ; 9th bit (ACK), hidden from the CRC unit
    nop               side 0 [2]
    wait  1 gpio 13
    crc   off
    in    pins, 1            [3]
    crc   on          side 1
    push  block
    jmp   !y, next
    set   pindirs, 3       [7]
    set   pindirs, 1       [7]
    wait  1 gpio 13
    set   pindirs, 0       [7]    ; STOP
.wrap
