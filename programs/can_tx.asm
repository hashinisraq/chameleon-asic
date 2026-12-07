; CAN 2.0 transmitter: bit timing, arbitration and bit monitoring, ACK check, interframe gap.
; The host supplies the frame already bit-stuffed (SOF .. CRC delimiter) and keeps CRC-15
; and stuffing in software. Bit = 10 ticks, sample point 70 %:
; CLKDIV = f_clk / (10 x bitrate) (30 MHz: 500 kbit/s -> 6).
; TX words: header = number of frame bits - 1, then the bits, 16 per word, time order LSB first.
; RX word: 0xFFFF = sent and ACKed, 0xFFFE = no ACK, other = arbitration lost or bit error,
; value = bits remaining at that point (restart the engine to flush the aborted frame).
; Pins: TXD = OUT_BASE = SET_BASE (counts 1), RXD = JMP_PIN. OUT_SHR = 1, AUTOPULL = 1,
;       PULL_THRESH = 16.
    set   pins, 1                 ; recessive
.wrap_target
next:
    pull  block
    out   x, 16                   ; bit count - 1
bit:
    out   y, 1                    ; tick 0
    mov   pins, y          [4]    ; tick 1: drive the bit
    jmp   !y, dom                 ; tick 6
rec:
    jmp   pin, ok                 ; tick 7: sample point - bus still recessive
    jmp   lost                    ; dominant: arbitration lost
dom:
    jmp   pin, lost               ; tick 7: dominant sent but bus recessive: bit error
ok:
    jmp   x--, bit         [1]    ; 10 ticks per bit on every path
    nop                           ; ACK slot, tick 0
    set   pins, 1          [5]    ; recessive in the ACK slot
    jmp   pin, noack              ; tick 7: a receiver must pull the bus dominant
    mov   isr, ~null              ; 0xFFFF: ACKed
    jmp   done
noack:
    mov   isr, ~null
    in    null, 1                 ; 0xFFFE: no ACK
done:
    push  block
    set   y, 31
gap:
    jmp   y--, gap         [3]    ; >= 11 recessive bits (ACK delimiter, EOF, IFS)
.wrap
lost:
    set   pins, 1                 ; back off: recessive
    mov   isr, x
    push  block
halt:
    jmp   halt                    ; wait for the host to restart the engine
