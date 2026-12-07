; UART RX, 8N1, LSB first, 8x oversampling
; Config: CLKDIV = f_clk / (8 * baud), IN_BASE = JMP_PIN = RX pin, IN_SHR = 1 (LSB first)
; RX FIFO word: received byte in [7:0].
; Framing error (stop bit low): byte dropped, host IRQ set, engine waits for idle line.
.wrap_target
start:
    wait  0 pin 0           ; start-bit falling edge
    set   x, 7        [10]  ; 1 + 10 ticks: move to the middle of data bit 0
bitloop:
    in    pins, 1           ; sample data bit (enters ISR[15])
    jmp   x--, bitloop  [6] ; 1 + 7 = 8 ticks per bit
    jmp   pin, good         ; middle of stop bit: must be high
    irq                     ; framing error -> host IRQ
    wait  1 pin 0           ; wait for the line to go idle again
    jmp   start
good:
    in    null, 8           ; shift byte from ISR[15:8] down to [7:0]
    push  block
.wrap
