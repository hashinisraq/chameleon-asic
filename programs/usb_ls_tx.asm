; USB low-speed (1.5 Mbit/s) transmitter: NRZI encoding, bit stuffing and EOP in the engine.
; 8 ticks per bit: CLKDIV = f_clk / 12 MHz (30 MHz: 2.5).
; Pins: D+ = OUT_BASE = SET_BASE = IN_BASE, D- = next pin; OUT_COUNT = SET_COUNT = 2.
; Line states (D+, D-): J = 0b10 (idle), K = 0b01, SE0 = 0b00.
; Config: OUT_SHR = 1, AUTOPULL = 1, PULL_THRESH = 8. One byte per TX word, LSB first:
; SYNC (0x80), PID, data, CRC16. When the FIFO runs empty at a byte boundary the engine
; sends EOP (SE0 for 2 bits, then J) and waits for the next packet.
    set   pins, 2                 ; J
idle:
    mov   x, status
    jmp   !x, start
    jmp   idle
start:
    set   y, 5                    ; stuff after six consecutive 1s
pad:
    nop
bit:
    out   x, 1                    ; bit slot: transitions happen at tick 2
    jmp   !x, zero
one:
    jmp   y--, keep
    nop                 [6]       ; sixth 1: no transition, then a stuffed 0
    mov   pins, ~pins             ; stuffed 0 = transition
    set   y, 5
    jmp   chk
keep:
    nop                           ; 1 = no transition
    jmp   chk
zero:
    mov   pins, ~pins             ; 0 = transition
    set   y, 5          [1]
chk:
    mov   x, status               ; end of every bit: 3 ticks on every path
    jmp   !osre, pad
    jmp   !x, bit
    nop                 [1]
    set   pins, 0       [15]      ; EOP: SE0 for 2 bits
    set   pins, 2       [7]       ; J for 1 bit
    jmp   idle
