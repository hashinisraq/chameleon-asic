; UART TX 8N1 with RS-485 driver enable. DE goes high one bit time before the first start
; bit and drops one bit time after the last stop bit once the TX FIFO is empty.
; Config: as uart_tx.asm (OUT_BASE = SIDE_BASE = TX, OUT_COUNT 1, OUT_SHR 1)
;         plus SET_BASE = DE (SET_COUNT 1).
.side_set 1 opt
idle:
    set   pins, 0                 ; DE low: transceiver in receive mode
    pull  block       side 1
    set   pins, 1        [7]      ; DE high, one bit of guard time
send:
    set   x, 7        side 0 [7]  ; start bit
bitloop:
    out   pins, 1
    jmp   x--, bitloop      [6]
    nop               side 1 [7]  ; stop bit
    mov   x, status               ; all ones when the TX FIFO is empty
    jmp   !x, more
    jmp   idle           [7]      ; hold DE one more bit time
more:
    pull  block
    jmp   send
