; USB full-speed (12 Mbit/s) transmitter, Chameleon only. NRZI and bit stuffing in the
; LINECODE unit; 4 ticks per bit: f_clk = 48 MHz, CLKDIV 1 (no fractional jitter).
; Pins: D- = OUT_BASE = SET_BASE, D+ = next pin (LC_DIFF drives it inverted), SET_COUNT 2.
;   (Same pin order as usb_ls_tx_lc.asm with D+ and D- swapped: full speed J is D+ high.)
; Config: LINECODE 2 (NRZI), STUFF_N 6, LC_DIFF 1, OUT_SHR 1, AUTOPULL 1, PULL_THRESH 32.
; TX words: first the number of line bits minus 1 (data bits of SYNC, PID, payload, CRC16
; plus the stuffed bits; host/drivers.py usb_fs_words() computes it), then the bytes packed
; LSB first into 32-bit words. The host link is slower than 12 Mbit/s, so a packet must fit
; the 4-word TX FIFO: header + 3 words = SYNC, PID and up to 8 data bytes with CRC16.
; The loop jump has 2 delay ticks, so a taken jump at CLKDIV 1 costs no extra clock.
    set   pins, 2                 ; J (D- 0, D+ 1)
.wrap_target
    pull  block                   ; header word (drops what is left of the last packet)
    out   x, 32
    lc    reset 0                 ; NRZI level J, run count 0
bit:
    out   pins, 1                 ; t0: data bit (autopull), or a stuffed 0
    jmp   x--, bit     [2]        ; t1-3
    set   pins, 0      [7]        ; EOP: SE0 for 2 bits
    set   pins, 2      [3]        ; J for 1 bit
.wrap
