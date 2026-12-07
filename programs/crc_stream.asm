; Feed bytes from the TX FIFO through the CRC unit (MSB first). Read result with RD_DBG 5.
; Config: OUT_SHR = 0, CRC_SNOOP_IN = 0. Host writes bytes left-aligned (byte << 8).
    crc   reset
    crc   on
.wrap_target
    pull  block
    out   null, 8
.wrap
