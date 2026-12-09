; BiSS-C master for absolute position encoders (point-to-point, sensor data), Chameleon
; only. Clocks MA, waits for the encoder's acknowledge and start bit, reads the position,
; the error and warning bits and the CRC-6, and checks the CRC-6 in the CRC unit (it
; absorbs the received bits as they arrive). MA = tick / 4 (1 MHz: tick 4 MHz, CLKDIV 12.5).
; The encoder changes SLO after each rising edge of MA; this reads it at the next one.
; Pins: MA = SIDE_BASE (SIDE_COUNT 1, idle high); SLO = IN_BASE = JMP_PIN.
; Config: IN_SHR 0 (MSB first), CRC_SNOOP_IN 1, CRC_POLY 0x03 (x^6 + x + 1),
; CRC_WIDTH 6, CRC_INIT 0.
; TX word: number of position bits - 1 (up to 31). RX words per read: the position
; (right aligned), then [7:0] = nE, nW and the received (inverted) CRC-6, then the CRC-6
; computed here: the read is good when it equals ~(received) & 0x3F.
.side_set 1
.wrap_target
    pull  block        side 1
    out   y, 32        side 1     ; position bits - 1
    wait  1 pin 0      side 1     ; encoder ready (SLO high after its timeout)
    crc   reset        side 1
ack:
    nop                side 0 [1]
    jmp   pin, ack     side 1 [1] ; clock until the acknowledge (SLO low)
start:
    nop                side 0 [1]
    jmp   pin, cds     side 1 [1] ; clock until the start bit (SLO high)
    jmp   start        side 1
cds:
    nop                side 0 [1]
    nop                side 1 [1] ; this edge reads the CDS bit: skipped
    crc   on           side 1
    mov   x, y         side 1
pos:
    nop                side 0 [1]
    in    pins, 1      side 1 [1]
    jmp   x--, pos     side 1
    push  block        side 1     ; RX 1: position
    nop                side 0 [1]
    in    pins, 1      side 1 [1] ; nE
    nop                side 0 [1]
    in    pins, 1      side 1 [1] ; nW
    crc   off          side 1
    set   x, 5         side 1
crc6:
    nop                side 0 [1]
    in    pins, 1      side 1 [1]
    jmp   x--, crc6    side 1
    push  block        side 1     ; RX 2: nE, nW, received CRC-6
    mov   isr, crc     side 1
    push  block        side 1     ; RX 3: CRC-6 computed here
.wrap
