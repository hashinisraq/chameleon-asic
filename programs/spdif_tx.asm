; S/PDIF (IEC 60958 consumer, AES3 framing) transmitter, Chameleon only. Biphase mark
; with B / M / W preambles; 4 ticks per cell (2 cells per bit, 64 cells per subframe).
; 48 kHz stereo: cell rate 6.144 MHz, tick 24.576 MHz (f_clk 49.152 MHz, CLKDIV 2; or
; 50 MHz with a fractional divider of 2.03).
; Pin: OUT_BASE (OUT_COUNT 1) to the optical transmitter or a coax buffer.
; Config: OUT_SHR 1, AUTOPULL 1, PULL_THRESH 32. TX stream, LSB first, 35 bits per subframe
; across 32-bit words: 7 preamble flags (cells 1-7: 1 = transition at the cell's start;
; cell 0 always has one), then the 28 time slots 4-31 (4 aux bits, 20 audio bits LSB
; first, V, U, C, P with even parity). host/drivers.py SpdifTx packs samples. The stream
; must not run dry while playing (3.4 Mbit/s of TX data at 48 kHz).
; ISR holds the line level; each cell starts at a `mov pins, isr`.
    mov   isr, null
    mov   pins, isr
    mov   isr, ~isr
.wrap_target
p0: mov   pins, isr               ; preamble cell 0 (always a transition)
    out   y, 1                    ; flag for cell 1
    jmp   !y, z0
    mov   isr, ~isr
p1: mov   pins, isr
    out   y, 1
    jmp   !y, z1
    mov   isr, ~isr
p2: mov   pins, isr
    out   y, 1
    jmp   !y, z2
    mov   isr, ~isr
p3: mov   pins, isr
    out   y, 1
    jmp   !y, z3
    mov   isr, ~isr
p4: mov   pins, isr
    out   y, 1
    jmp   !y, z4
    mov   isr, ~isr
p5: mov   pins, isr
    out   y, 1
    jmp   !y, z5
    mov   isr, ~isr
p6: mov   pins, isr
    out   y, 1
    jmp   !y, z6
    mov   isr, ~isr
p7: mov   pins, isr               ; preamble cell 7
    mov   isr, ~isr               ; the first data bit starts with a transition
    set   x, 27
    nop
bit:
    mov   pins, isr               ; t0: bit boundary
    out   y, 1                    ; t1
    jmp   !y, zd                  ; t2
    mov   isr, ~isr               ; t3: a 1 toggles in the middle
mid:
    mov   pins, isr               ; t4: middle
    mov   isr, ~isr               ; t5: next boundary (data bit or preamble cell 0)
    jmp   x--, bit     [1]        ; t6-7
.wrap
zd: jmp   mid                     ; t3
z0: jmp   p1
z1: jmp   p2
z2: jmp   p3
z3: jmp   p4
z4: jmp   p5
z5: jmp   p6
z6: jmp   p7
