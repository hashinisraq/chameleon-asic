; WS2812 / NeoPixel driver, 800 kHz, one TX word per color byte ([15:8], GRB order).
; Bit = 10 ticks: '1' = 7 high + 3 low, '0' = 2 high + 8 low.
; Config: SIDE_BASE = DOUT, CLKDIV = f_clk / 8 MHz (60 MHz: 7.5), OUT_SHR = 0,
;         AUTOPULL = 1, PULL_THRESH = 8. An empty FIFO leaves DOUT low (= reset/latch).
.side_set 1
.wrap_target
bitloop:
    out   x, 1          side 0 [2]   ; low  3 ticks, fetch next bit
    jmp   !x, do_zero   side 1 [1]   ; high 2 ticks
do_one:
    jmp   bitloop       side 1 [4]   ; high 5 more ticks
do_zero:
    nop                 side 0 [4]   ; low  5 ticks
.wrap
