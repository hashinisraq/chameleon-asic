; Manchester decoder (IEEE 802.3 convention), locks onto mid-bit transitions.
; After each mid-bit edge it samples the new level (= the bit), waits 3/4 of a bit to skip
; a possible boundary edge, then waits for the next opposite edge.
; Half bit must be 8 ticks at the receiver's CLKDIV (same rate as manchester_tx.asm).
; RX words: 16 decoded bits each, in time order LSB first (AUTOPUSH, PUSH_THRESH 16, IN_SHR 1).
; Lock on a preamble of alternating bits; the host finds the start delimiter in the stream.
; Config: IN_BASE = JMP_PIN = RX.
.wrap_target
bit:
    jmp   pin, is_high
    wait  1 pin 0              ; low -> rising mid-bit edge: '1'
    in    pins, 1       [9]
    jmp   bit
is_high:
    wait  0 pin 0              ; high -> falling mid-bit edge: '0'
    in    pins, 1       [9]
.wrap
