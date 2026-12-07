; SPI controller, mode 0 (CPOL=0, CPHA=0), full duplex, MSB first
; Config: SIDE_BASE = SCK, OUT_BASE = MOSI, IN_BASE = MISO, OUT_COUNT = 1
;         AUTOPULL = AUTOPUSH = 1, PULL_THRESH = PUSH_THRESH = 8, OUT_SHR = IN_SHR = 0
;         Host writes bytes left-aligned (byte << 8). SCK = tick_rate / 4
.side_set 1
.wrap_target
    out   pins, 1   side 0 [1]    ; MOSI changes while SCK low
    in    pins, 1   side 1 [1]    ; SCK rises, sample MISO
.wrap
