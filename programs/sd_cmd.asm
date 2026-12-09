; SD card command line (SD bus mode, CMD + CLK), Chameleon only: sends a 48-bit command
; with its CRC-7 from the CRC unit, then reads a 48-bit response (R1, R3, R6, R7) and
; recomputes its CRC-7 by replaying the received bits through the CRC unit.
; CLK = tick / 4 (400 kHz for card identification: tick 1.6 MHz, CLKDIV 31.25 at 50 MHz).
; The host drives CMD on CLK low; the card drives it after the falling edge; both sample
; on the rising edge.
; Pins: CLK = SIDE_BASE (SIDE_COUNT 1); CMD = OUT_BASE = SET_BASE = IN_BASE = JMP_PIN on a
; uio pin with a pull-up (OUT_COUNT 1, SET_COUNT 1).
; Config: OUT_SHR 0, IN_SHR 0 (MSB first), CRC_POLY 0x09, CRC_WIDTH 7, CRC_INIT 0.
; TX words: [31:24] 0x40 | command index, [23] 1 = read a response; then the argument.
; RX words for a response: [31:24] first byte (0, transmission bit, index), the 32-bit
; content, [7:0] received CRC-7 and end bit, then the CRC-7 computed here (must equal
; RX 3 >> 1; R3 has no CRC: its field is all ones).
.side_set 1
    set   pins, 1      side 0
    set   pindirs, 1   side 0
.wrap_target
    pull  block        side 0
    crc   reset        side 0
    crc   on           side 0
    set   x, 7         side 0
hdr:
    out   pins, 1      side 0 [1] ; start, transmission, index
    jmp   x--, hdr     side 1 [1]
    crc   off          side 0
    out   y, 1         side 0     ; response wanted?
    crc   on           side 0
    pull  block        side 0
    set   x, 31        side 0
arg:
    out   pins, 1      side 0 [1]
    jmp   x--, arg     side 1 [1]
    crc   off          side 0
    mov   isr, crc     side 0     ; CRC-7, right aligned
    in    null, 25     side 0     ; to the top of ISR
    mov   osr, isr     side 0
    set   x, 6         side 0
crc7:
    out   pins, 1      side 0 [1]
    jmp   x--, crc7    side 1 [1]
    set   pins, 1      side 0 [1] ; end bit
    nop                side 1 [1]
    jmp   !y, idle     side 0
    set   pindirs, 0   side 0     ; release CMD for the response
wait:
    nop                side 0 [1]
    jmp   pin, wait    side 1 [1] ; rising edge: still high, no start bit yet
    mov   isr, null    side 0
    set   x, 6         side 0 [1] ; start bit was 0 (ISR holds it); 7 more header bits
rhdr:
    nop                side 1 [1]
    in    pins, 1      side 0     ; sample at the rising edge ...
    jmp   x--, rhdr    side 0     ; ... (2 ticks after the falling edge)
    in    null, 24     side 0     ; first byte to the top
    mov   y, isr       side 0
    push  block        side 0     ; RX 1: first byte << 24
    set   x, 31        side 0
rarg:
    nop                side 1 [1]
    in    pins, 1      side 0
    jmp   x--, rarg    side 0
    mov   x, isr       side 0
    push  block        side 0     ; RX 2: content
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    nop                side 1 [1]
    in    pins, 1      side 0
    nop                side 0
    push  block        side 0     ; RX 3: received CRC-7 and end bit
    set   pins, 1      side 0
    set   pindirs, 1   side 0
    crc   reset        side 0     ; recompute the CRC-7 of what was received
    crc   on           side 0
    mov   osr, y       side 0
    out   null, 8      side 0     ; the CRC unit takes up to 8 bits per instruction
    mov   osr, x       side 0
    out   null, 8      side 0
    out   null, 8      side 0
    out   null, 8      side 0
    out   null, 8      side 0
    crc   off          side 0
    mov   isr, crc     side 0
    push  block        side 0     ; RX 4: CRC-7 computed here
idle:
    nop                side 0
.wrap
