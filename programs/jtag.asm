; JTAG controller (generic TMS/TDI/TDO shifter) - 2 instructions.
; Each TX word carries 8 TCK cycles, LSB first: bit 2k = TDI, bit 2k+1 = TMS for cycle k.
; Each RX word carries 16 TDO samples, LSB first (sampled on the TCK rising edge).
; The host builds TMS sequences (state moves) and TDI data in software.
; Config: SIDE_BASE = TCK, OUT_BASE = TDI (OUT_COUNT 2: TDI, TMS on consecutive pins),
;         IN_BASE = TDO, OUT_SHR = IN_SHR = 1, AUTOPULL = AUTOPUSH = 1,
;         PULL_THRESH = 16, PUSH_THRESH = 16. TCK = tick_rate / 4.
.side_set 1
.wrap_target
    out   pins, 2   side 0 [1]    ; TCK low: drive TDI and TMS
    in    pins, 1   side 1 [1]    ; TCK rising: TAP samples TDI/TMS, we sample TDO
.wrap
