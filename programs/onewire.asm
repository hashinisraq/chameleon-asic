; 1-Wire controller (Dallas/Maxim), open drain via PINDIRS. DQ needs a ~4.7k pull-up.
; Tick = 2 us: CLKDIV = f_clk / 500 kHz (30 MHz: 60).
; TX word (LSB first): [1:0] op: 0 = reset + presence, 1 = write byte, 2 = read byte
;                      [9:2] for writes: the byte INVERTED (~byte), LSB first
; RX word: reset -> [0] = DQ at ~66 us (0 = a device answered); read -> byte in [15:8]
; CRC unit snoops the read bits and is cleared on every bus reset. Dallas CRC-8:
;   CRC_POLY = 0x31, CRC_WIDTH = 8, CRC_SNOOP_IN = 1. The CRC of a ROM code or
;   scratchpad including its CRC byte reads back as 0 (RD_DBG 5).
; Config: SET_BASE = OUT_BASE = IN_BASE = DQ (counts 1), OUT_SHR = IN_SHR = 1.
    crc   on
.wrap_target
next:
    pull  block
    out   y, 2
    jmp   y--, op12
    ; ---- reset pulse and presence detect
    crc   reset
    set   pindirs, 1
    set   x, 7          [31]
rlow:
    jmp   x--, rlow     [29]      ; 64 + 8 x 60 = 544 us low
    set   pindirs, 0    [31]      ; release, wait 64 us
    mov   isr, pins               ; presence sample (not seen by the CRC unit)
    set   x, 7          [31]
rhigh:
    jmp   x--, rhigh    [25]      ; recovery
    push  block
    jmp   next
op12:
    jmp   y--, read
    ; ---- write one byte (inverted bits: 1 = hold the line low)
    set   x, 7
wbit:
    set   pindirs, 1    [2]       ; slot start: low 6 us
    out   pindirs, 1    [27]      ; '1': release now; '0': keep low 56 us more
    set   pindirs, 0    [1]       ; release
    jmp   x--, wbit     [1]
    jmp   next
read:
    set   x, 7
rbit:
    set   pindirs, 1              ; low 2 us
    set   pindirs, 0    [4]       ; release
    in    pins, 1       [26]      ; sample 12 us into the slot
    jmp   x--, rbit
    push  block
.wrap
