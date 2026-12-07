; UART RX, 8 data bits + parity + 1 stop, 8x oversampling.
; Parity is checked by the CRC unit in 1-bit mode (data + parity must XOR to 0):
;   CRC_WIDTH = 1, CRC_POLY = 1, CRC_SNOOP_IN = 1, CRC_INIT = 0 (even) or 1 (odd).
; RX word: [7:0] data, [8] received parity bit. Parity error -> IRQ (word still pushed).
; Framing error (stop bit low) -> IRQ, word dropped, waits for the idle line.
; Config: CLKDIV = f_clk / (8 x baud), IN_BASE = JMP_PIN = RX, IN_SHR = 1.
    crc   on
.wrap_target
start:
    wait  0 pin 0
    crc   reset
    set   x, 8          [9]   ; to the middle of data bit 0 (12 ticks after the edge)
bitloop:
    in    pins, 1             ; 8 data bits + parity
    jmp   x--, bitloop  [6]
    jmp   pin, stopok
    irq                       ; framing error
    wait  1 pin 0
    jmp   start
stopok:
    mov   y, crc              ; 0 = parity OK
    jmp   !y, good
    irq                       ; parity error
good:
    in    null, 7             ; right-align 9 bits
    push  block
.wrap
