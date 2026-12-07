; UART TX, 8 data bits + parity + 1 stop (8E1 / 8O1), LSB first, 8 ticks per bit.
; The parity bit comes from the CRC unit in 1-bit mode (running XOR of the data bits):
;   CRC_WIDTH = 1, CRC_POLY = 1, CRC_SNOOP_IN = 0, CRC_INIT = 0 (even) or 1 (odd).
; Config otherwise as uart_tx.asm: OUT_BASE = SIDE_BASE = TX, OUT_COUNT 1, OUT_SHR 1.
.side_set 1 opt
    crc   on
.wrap_target
    pull  block      side 1 [7]   ; stop bit / idle
    crc   reset      side 0       ; start bit begins
    set   x, 7              [6]   ; start bit: 8 ticks in total
bitloop:
    out   pins, 1
    jmp   x--, bitloop      [6]
    mov   pins, crc         [7]   ; parity bit
.wrap
