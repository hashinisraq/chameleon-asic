; I2C controller (byte level, open-drain via PINDIRS: dir 1 = pull low, 0 = release)
; One TX FIFO word per byte:
;   [15] START (or repeated START) before the byte
;   [14] STOP after the byte
;   [13:6] byte to send (send 0xFF to read: SDA released)
;   [5]  9th bit: 1 = release (write: target ACKs), 0 = controller ACK (read), 1 = NACK (last read)
; One RX FIFO word per byte: [8:1] = SDA bits sampled (read data), [0] = 9th bit (0 = ACK)
; Config: SET_BASE = OUT_BASE = IN_BASE = SDA, SET_COUNT = 2 (SDA, SCL), OUT_COUNT = 1,
;         SIDE_BASE = SCL, OUT_SHR = IN_SHR = 0, pull-ups on SDA and SCL.
;         SCL period = 18 ticks (100 kHz at 60 MHz: CLKDIV = 33.33)
; Clock stretching: every SCL release waits until SCL is really high.
.side_set 1 opt pindirs
    set   pins, 0                 ; output latches low; lines driven only via PINDIRS
.wrap_target
next:
    pull  block
    out   x, 1                    ; x = START flag
    out   y, 1                    ; y = STOP flag
    jmp   !x, bits
    set   pindirs, 2       [7]    ; SCL low, SDA released (safe for repeated START)
    set   pindirs, 0       [7]    ; release SCL
    wait  1 gpio 13               ; SCL really high (stretching)
    set   pindirs, 1       [7]    ; SDA falls while SCL high = START
    set   pindirs, 3       [7]    ; SCL low
bits:
    mov   osr, ~osr               ; 0 bits -> pull low, 1 bits -> release
    set   x, 8                    ; 9 bits: 8 data + ACK
bitloop:
    out   pindirs, 1  side 1 [7]  ; drive SDA while SCL low
    nop               side 0 [2]  ; release SCL
    wait  1 gpio 13               ; clock stretching
    in    pins, 1            [4]  ; sample SDA while SCL high
    jmp   x--, bitloop side 1     ; SCL low
    push  block                   ; 9 sampled bits to host
    jmp   !y, next
    set   pindirs, 3       [7]    ; SDA low, SCL low
    set   pindirs, 1       [7]    ; release SCL (SDA still low)
    wait  1 gpio 13
    set   pindirs, 0       [7]    ; SDA rises while SCL high = STOP
.wrap
