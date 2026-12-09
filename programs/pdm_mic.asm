; PDM microphone input (MEMS microphones such as the SPH0641 or MP34DT01), Chameleon only:
; the engine drives the PDM clock and packs 32 one-bit samples per RX word (the host
; decimates to PCM). CLK = tick / 2; the data bit is read just before the clock rises
; again, half a clock period after the microphone updates it on the rising edge
; (L/R select = GND). 3.072 MHz PDM clock (48 kHz x 64): tick 6.144 MHz.
; Pins: CLK = SIDE_BASE (SIDE_COUNT 1), DATA = IN_BASE.
; Config: IN_SHR 1 (first sample in bit 0), AUTOPUSH 1, PUSH_THRESH 32.
.side_set 1
.wrap_target
    nop                side 1     ; clock high: the microphone puts out the next bit
    in    pins, 1      side 0     ; read it as the clock goes low
.wrap
