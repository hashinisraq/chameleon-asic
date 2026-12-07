; SPI target (peripheral), mode 0, MSB first.
; Inputs: MOSI = IN_BASE, SCK = IN_BASE + 1, CS_N = IN_BASE + 2 (JMP_PIN = CS_N).
; Output: MISO = OUT_BASE (OUT_COUNT 1). OUT_SHR = IN_SHR = 0. CLKDIV 1.
; TX FIFO: reply bytes ([15:8]); 0xFF is sent when the FIFO is empty.
; RX word: received byte in [7:0]. A byte slot started with CS_N low consumes one reply.
; The engine follows SCK: SCK half-period must be >= 6 clocks (SCK <= f_clk / 12).
.wrap_target
start:
    mov   isr, null
    wait  0 pin 2               ; CS_N low
byte:
    jmp   pin, start            ; CS_N high: transaction ended
    mov   x, ~null
    pull  noblock               ; reply byte, or 0xFFFF if the TX FIFO is empty
    set   x, 7
bit:
    jmp   pin, start
    wait  0 pin 1               ; SCK low
    out   pins, 1               ; MISO = next bit
    wait  1 pin 1               ; SCK rising: controller samples MISO
    in    pins, 1               ; sample MOSI
    jmp   x--, bit
    push  noblock
    jmp   byte
.wrap
