; SPI controller, mode 1 (CPOL=0, CPHA=1), MSB first, with chip select
; TX word: [15:8] byte to send, [0] 1 = last byte of the transaction (raise CS after it)
; RX word: [7:0] byte received (one per TX word)
; Config: SIDE_BASE = SCK, OUT_BASE = MOSI (OUT_COUNT 1), IN_BASE = MISO,
;         SET_BASE = CS (SET_COUNT 1), OUT_SHR = IN_SHR = 0. SCK = tick_rate / 4.
.side_set 1 opt
    set   pins, 1                  ; CS idle high
.wrap_target
next:
    pull  block        side 0      ; SCK idle level while waiting
    set   pins, 0                  ; CS low
    set   x, 7
bitloop:
    out   pins, 1      side 1 [1]  ; leading edge: launch MOSI
    in    pins, 1      side 0      ; trailing edge: sample MISO
    jmp   x--, bitloop
    push  block        side 0      ; SCK back to idle
    out   null, 7                  ; skip to the 'last' flag
    out   y, 1
    jmp   !y, next
    set   pins, 1            [3]   ; CS high: end of transaction
.wrap
