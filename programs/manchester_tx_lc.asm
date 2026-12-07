; Manchester transmitter using the line coder (IEEE 802.3: 1 = low then high).
; One instruction: every OUT drives one half bit; the line coder consumes a data bit
; every second OUT. Half bit = 1 + delay ticks: up to f_clk / 2 bit/s with CLKDIV 1.
; Pin: TXD = OUT_BASE. Config: LINECODE 3, OUT_SHR 1 (LSB first), AUTOPULL 1.
; The line holds its last level when the FIFO runs empty.
.wrap_target
    out   pins, 1      [1]        ; half bit: 2 ticks (example)
.wrap
