; MIL-STD-1553 bus controller transmitter, Chameleon only. 1 Mbit/s Manchester II with
; 3-bit-time syncs; words of a message go out back to back with no gap.
; 8 ticks per bit: tick = 8 MHz (CLKDIV 6 at 48 MHz, 6.25 at 50 MHz).
; Pins (to the bus transceiver, e.g. HI-1573): TXB = OUT_BASE = SET_BASE,
; TXA = next pin (SET_COUNT 2). The line coder's Manchester with LC_DIFF puts the 1553
; polarity (1 = high then low) on TXA. Bus released (both low) between messages.
; Config: LINECODE 3, LC_DIFF 1, OUT_SHR 1, AUTOPULL 1, PULL_THRESH 32.
; TX stream (LSB first, packed into 32-bit words): per word a 2-bit header (1 = data sync,
; 2 = command / status sync) then 17 bits (16 data bits MSB first, odd parity); header
; 0 ends the message. host/drivers.py Mil1553Tx packs it.
idle:
    set   pins, 0                 ; bus released
start:
    out   y, 2                    ; header (waits for the host between messages)
    jmp   y--, sel                ; 0 = no word: stay idle
    jmp   idle
sel:
    jmp   !y, dsync               ; header 1 (now 0) -> data sync, 2 (now 1) -> command
csync:
    set   pins, 2      [11]       ; command / status sync: TXA high for 1.5 bits
    set   pins, 1      [8]        ;                        then low for 1.5 bits
    lc    reset 0
    set   x, 31
    jmp   data
dsync:
    set   pins, 1      [11]       ; data sync: TXA low for 1.5 bits
    set   pins, 2      [9]        ;            then high for 1.5 bits
    lc    reset 0
    set   x, 31
data:
    out   pins, 1      [1]        ; half bit, 4 ticks (32 halves = 16 bits)
    jmp   x--, data    [1]
    out   pins, 1      [3]        ; parity bit, first half
    out   pins, 1                 ; second half: 3 ticks left to pick the next word
    out   y, 2
    jmp   y--, sel                ; the next sync starts exactly at the bit boundary
    jmp   idle                    ; end of message: bus released at the bit boundary
