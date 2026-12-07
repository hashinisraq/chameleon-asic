; Logic analyzer: the engine waits for a trigger, then samples pins forever, one sample per
; tick (set the sample rate with CLKDIV). Samples are packed 16 per RX word (autopush).
;   IN_BASE      = first pin to sample (any of the 20: ui3..7, uo0..6, uio0..7). An engine can
;                  sample the OUTPUT pins of the other engines (uo is fed back internally),
;                  so the chip can watch itself, or a bus it is driving, without wiring.
;   trigger      = 'wait 1 pin 0' + 'wait 0 pin 0': start on a falling edge of the first
;                  sampled pin. Swap the two for a rising edge, or delete both for no trigger.
;   channels     = change 'in pins, 1' to 'in pins, 2' / 4 / 8 for more channels
;                  (PUSH_THRESH = 16 still packs whole samples when it is a multiple).
; Config: IN_BASE, AUTOPUSH=1, PUSH_THRESH=16, IN_SHR=1 (first sample in bit 0), CLKDIV.
; The host must drain the RX FIFO faster than words are made: 16 samples per word, so
; CLKDIV >= (clocks for one host RX read) / 16 for gap-free capture. If the FIFO fills,
; 'in' stalls and the capture pauses (the samples stay correct, the timeline gets a gap).
    wait  1 pin 0
    wait  0 pin 0
.wrap_target
    in    pins, 1
.wrap
