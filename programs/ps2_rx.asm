; PS/2 device-to-host receiver (keyboard / mouse). DATA = IN_BASE, CLK = IN_BASE + 1.
; Follows the device clock (no CLKDIV dependency). Odd parity is checked by the CRC unit
; in 1-bit mode (running XOR of all 11 frame bits must be 0):
;   CRC_WIDTH = 1, CRC_POLY = 1, CRC_INIT = 0, CRC_SNOOP_IN = 1.
; RX word: [0] start, [8:1] data, [9] parity, [10] stop. Bad parity -> host IRQ.
    crc   on
.wrap_target
    crc   reset
    set   x, 10                ; 11 bits
bitloop:
    wait  0 pin 1              ; CLK falling: DATA is valid
    in    pins, 1
    wait  1 pin 1
    jmp   x--, bitloop
    mov   y, crc               ; 0 = parity (and stop) consistent
    jmp   !y, good
    irq                        ; parity error
good:
    in    null, 5              ; right-align the 11 bits
    push  noblock
.wrap
