; I2C target (peripheral) with clock stretching; the register map lives in host software.
; After each byte the engine holds SCL low, pushes the byte and waits for the host's reply.
; RX words: 0x00..0xFF = byte on the bus (the first byte after a STOP/reset or after
;           0xFFFE is an address), 0xFFFE = repeated START, 0xFFFF = STOP (also once at start)
; TX word (reply to every byte): [0] 9th bit: 1 = ACK (pull SDA low), 0 = release
;           [8:1] next byte to transmit (read transfers), bit 7 first, INVERTED; 0 otherwise
; In a read transfer a NACK from the controller releases SDA automatically.
; Pins: SDA = IN_BASE = OUT_BASE (OUT_COUNT 1), SCL = SIDE_BASE = JMP_PIN = gpio 13.
; Config: OUT_SHR = 1, IN_SHR = 0, CLKDIV 1 (Chameleon: 2). SDA and SCL need pull-ups.
.side_set 1 opt pindirs
event:
    mov   isr, ~x                 ; x = SDA level before the change: START 0xFFFE, STOP 0xFFFF
    push  noblock
.wrap_target
byte:
    wait  0 gpio 13               ; SCL low
    out   pindirs, 1              ; bit 7 (transmit) or release (receive)
    wait  1 gpio 13
    mov   isr, null
    in    pins, 1
    mov   x, isr                  ; SDA at the rising edge
poll:
    jmp   pin, chk                ; SCL still high
    jmp   bits                    ; SCL fell: x is bit 7
chk:
    mov   isr, null
    in    pins, 1
    mov   y, isr
    jmp   x!=y, event             ; SDA changed while SCL high: START or STOP
    jmp   poll
bits:
    mov   isr, x
    set   y, 6
bl:
    wait  0 gpio 13
    out   pindirs, 1              ; bits 6..0 (transmit) or release
    wait  1 gpio 13
    in    pins, 1
    jmp   y--, bl
    wait  0 gpio 13
    push  block       side 1      ; stretch SCL, byte to the host
    pull  block                   ; host reply
    out   pindirs, 1  side 0      ; 9th bit, release SCL
    wait  1 gpio 13
    mov   isr, null
    in    pins, 1
    mov   y, isr                  ; 9th bit on the bus
    jmp   !y, byte                ; ACK: carry on
    mov   osr, null               ; NACK: stop driving
.wrap
