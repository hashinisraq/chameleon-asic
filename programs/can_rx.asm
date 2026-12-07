; CAN bus sampler (listen-only monitor): hard sync on SOF, re-sync on every recessive to
; dominant edge, sample point 70 %. Bit = 10 ticks (same CLKDIV as can_tx.asm).
; RX words: 16 raw bus bits each (stuffed), time order LSB first. The host destuffs,
; checks CRC-15 and finds frames; idle bus words are 0xFFFF.
; Config: IN_BASE = JMP_PIN = RXD, IN_SHR = 1, AUTOPUSH = 1, PUSH_THRESH = 16.
    wait  0 pin 0                 ; first SOF
    nop                    [1]
edge:
    nop                    [3]
sample:
    in    pins, 1                 ; sample point
    jmp   pin, rec
dom:
    nop                    [6]
    jmp   sample
rec:
    set   y, 2
watch:
    jmp   pin, w2
    jmp   edge                    ; falling edge: re-sync
w2:
    jmp   y--, watch
    jmp   sample
