; USB low-speed transmitter using the hardware line coder: NRZI and bit stuffing in the
; LINECODE unit, so the program only moves bits and makes the EOP (14 instructions,
; compare usb_ls_tx.asm: 24 with stuffing in software).
; 8 ticks per bit: CLKDIV = f_clk / 12 MHz (30 MHz: 2.5).
; Pins: D+ = OUT_BASE = SET_BASE, D- = next pin (LC_DIFF drives it inverted), SET_COUNT 2.
; Config: LINECODE 2 (NRZI), STUFF_N 6, LC_DIFF 1, OUT_SHR 1, AUTOPULL 1, PULL_THRESH 8.
; TX words: one byte each, LSB first: SYNC (0x80), PID, data, CRC16. When the FIFO is
; empty at a byte boundary (and no stuff bit is pending) the engine sends EOP.
    set   pins, 2                 ; J (D+ 0, D- 1)
idle:
    mov   x, status
    jmp   !x, start
    jmp   idle
start:
    lc    reset 0                 ; NRZI level J, run count 0
bit:
    out   pins, 1      [4]        ; t0-4: data bit, or a stuffed 0 (consumes no data)
    jmp   !osre, more             ; t5: OSR has bits, or a stuff bit is pending
    mov   x, status               ; t6
    jmp   !x, bit                 ; t7: next byte in the FIFO
    set   pins, 0      [15]       ; EOP: SE0 for 2 bits
    set   pins, 2      [7]        ; J for 1 bit
    jmp   idle
more:
    nop                           ; t6
    jmp   bit                     ; t7
