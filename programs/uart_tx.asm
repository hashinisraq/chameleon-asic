; UART TX, 8N1, LSB first
; Config: CLKDIV = f_clk / (8 * baud), OUT_BASE = SIDE_BASE = TX pin, OUT_COUNT = 1, OUT_SHR = 1
.side_set 1 opt
.wrap_target
    pull  block      side 1 [7]   ; stop bit / idle high, fetch next byte
    set   x, 7       side 0 [7]   ; start bit, 8 ticks
bitloop:
    out   pins, 1                 ; data bit
    jmp   x--, bitloop      [6]   ; 1 + 7 = 8 ticks per bit
.wrap
