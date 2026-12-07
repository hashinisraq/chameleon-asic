; Bidirectional clocked shifter, used for SWD (ARM debug) and MDIO (Ethernet PHY management).
; The host builds each transaction as a list of segments:
;   header word: [0]   1 = host drives DATA (write), 0 = host releases and samples (read)
;                [5:1] bit count - 1   (write: 1..32, read: 1..16)
;   write: followed by ceil(n/16) data words, bits in time order, LSB first
;   read:  produces one RX word, the n sampled bits in [15:16-n] (first bit at bit 16-n)
; Timing: DATA changes while CLK is low; both sides sample on the CLK rising edge and the
; target drives after the rising edge. A turnaround cycle is a 1-bit read.
; Config: SIDE_BASE = CLK, OUT_BASE = IN_BASE = SET_BASE = DATA (counts 1),
;         OUT_SHR = IN_SHR = 1, AUTOPULL = 1, PULL_THRESH = 16. DATA needs a pull-up.
.side_set 1 opt
.wrap_target
next:
    pull  block        side 0
    out   x, 1                     ; direction
    out   y, 5                     ; bit count - 1
    out   null, 10                 ; drop rest of header: the next OUT autopulls data
    jmp   !x, read
    set   pindirs, 1               ; host drives DATA
wloop:
    out   pins, 1      side 0 [1]  ; DATA while CLK low
    jmp   y--, wloop   side 1 [1]  ; CLK rising: target samples
    jmp   next         side 0
read:
    set   pindirs, 0               ; release DATA
rloop:
    nop                side 0 [1]
    in    pins, 1      side 1 [1]  ; CLK rising: sample DATA
    jmp   y--, rloop
    push  block        side 0
.wrap
