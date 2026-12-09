# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Protocol batch 2 (Chameleon only): avionics, automotive, industrial, storage, audio,
display and control protocols on the golden model, each checked by an independent decoder
or reference device in model/protocols.py.  Run: python3 model/test_more_protocols.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from asm import assemble                                              # noqa: E402
from sim import Chip, WR_TXF, RD_RXF                                  # noqa: E402
import protocols as P                                                 # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def prog(name):
    with open(os.path.join(HERE, "..", "programs", name)) as f:
        return assemble(f.read())


def run(chip, eng, feed, cycles, device=None, rx_eng=None):
    """feed: [(cycle, word)], written while the TX FIFO has room. device(chip, cyc) returns
    (ui_in, uio_in) for this clock. Returns (uo per clock, uio_out per clock, rx words)."""
    pend, uo, uio, rx = list(feed), [], [], []
    for cyc in range(cycles):
        o = chip.outputs()
        uo.append(o[0])
        uio.append(o)
        while pend and pend[0][0] <= cyc and len(chip.eng[eng].txf) < 4:
            chip.host(WR_TXF, eng, 0, pend.pop(0)[1])
        ui, uin = device(chip, cyc) if device else (0, 0)
        chip.step(ui_in=ui, uio_in=uin)
        if rx_eng is not None:
            while chip.eng[rx_eng].rxf:
                rx.append(chip.host(RD_RXF, rx_eng))
    assert not pend, "words left unsent"
    return uo, uio, rx


def bit(levels, k):
    return [(v >> k) & 1 for v in levels]


# ---------------------------------------------------------------- ARINC 429
def test_arinc429_tx():
    div = 2
    chip = Chip()
    chip.load(0, prog("arinc429_tx.asm"), clkdiv_int=div, out_base=5, set_base=5,
              set_count=2, linecode=1, lc_diff=1, out_shr=1)
    chip.enable(1, restart=1)
    words = [P.arinc429_word(0o203, 0, 0x2ABCD, 3),         # label 203 (altitude), data
             P.arinc429_word(0o310, 1, 0x7FFFF, 0),
             P.arinc429_word(0o001, 2, 0x00001, 1),
             P.arinc429_word(0o377, 3, 0x40000, 2),
             P.arinc429_word(0o012, 0, 0x12345, 3)]
    uo, _, _ = run(chip, 0, [(0, w) for w in words], 8 * div * 37 * len(words) + 200)
    got = P.arinc429_decode(bit(uo, 0), bit(uo, 1), 8 * div)
    assert [w for w, _ in got] == words, [hex(w) for w, _ in got]
    assert all(g is None or g >= 4 for _, g in got), got              # >= 4 null bit times
    assert P.arinc429_fields(got[0][0]) == (0o203, 0, 0x2ABCD, 3, True)


# ---------------------------------------------------------------- MIL-STD-1553
def test_mil1553_messages():
    """Command word + 2 data words back to back (no gap), then a second message; syncs,
    Manchester II bits and odd parity checked by the receiver."""
    div = 2
    chip = Chip()
    chip.load(0, prog("mil1553_tx.asm"), clkdiv_int=div, out_base=5, set_base=5,
              set_count=2, linecode=3, lc_diff=1, out_shr=1, autopull=1, pull_thresh=0)
    chip.enable(1, restart=1)
    m1 = [("C", (5 << 11) | (0 << 10) | (3 << 5) | 2), ("D", 0xBEEF), ("D", 0x0000)]
    m2 = [("C", 0xFFFF), ("D", 0x8001)]
    s1, s2 = P.mil1553_stream(m1), P.mil1553_stream(m2)
    cpb = 8 * div
    feed = [(0, w) for w in s1] + [(cpb * 80, w) for w in s2]
    uo, _, _ = run(chip, 0, feed, cpb * 130)
    got = P.mil1553_decode(bit(uo, 1), bit(uo, 0), cpb)
    assert [(s, d) for s, d, _, _ in got] == m1 + m2, got
    assert all(ok for _, _, ok, _ in got)
    starts = [t for *_, t in got]
    assert starts[1] - starts[0] == 20 * cpb and starts[2] - starts[1] == 20 * cpb  # no gap
    assert starts[3] - starts[2] > 20 * cpb                                       # new message
    tail = uo[starts[4] + 20 * cpb + 2:]
    assert tail and all(v & 3 == 0 for v in tail)                    # bus released after


# ---------------------------------------------------------------- SENT
def test_sent_frames():
    div = 2
    chip = Chip()
    chip.load(0, prog("sent_tx.asm"), clkdiv_int=div, set_base=5, set_count=1, out_shr=0,
              crc_poly=0xD, crc_width=4, crc_init=0x3)
    chip.enable(1, restart=1)
    frames = [(0x0, [0x7, 0x3, 0xF, 0x0, 0x8, 0x1]), (0xC, [0xF] * 6), (0x3, [0] * 6),
              (0x5, [1, 2, 3, 4, 5, 6])]
    uo, _, _ = run(chip, 0, [(0, P.sent_word(s, d)) for s, d in frames],
                   div * (56 + 8 * 27 + 40) * len(frames))
    got = P.sent_decode(bit(uo, 0), div)
    assert [(s, d) for s, d, _ in got] == frames, got
    assert [c for *_, c in got] == [P.sent_crc4(d) for _, d in frames], got
    assert P.sent_crc4([0x7, 0x3, 0xF, 0x0, 0x8, 0x1]) == got[0][2]


# ---------------------------------------------------------------- DCC
def test_dcc_packets():
    div = 2                               # tick = 2 clocks = 4 us -> 1 clock = 2 us
    chip = Chip()
    chip.load(0, prog("dcc_tx.asm"), clkdiv_int=div, set_base=5, set_count=2, out_shr=1,
              autopull=1, pull_thresh=0)
    chip.enable(1, restart=1)
    p1 = P.dcc_packet(3, [0b01110110])                          # loco 3, speed step forward
    p2 = P.dcc_packet(0x7F, [0b10010000, 0x55])
    feed = [(0, w) for w in P.dcc_words(p1)] + [(9000, w) for w in P.dcc_words(p2)]
    uo, _, _ = run(chip, 0, feed, 16000)
    a, b = bit(uo, 0), bit(uo, 1)
    assert all(x != y for x, y in zip(a[20:], b[20:]))                # H-bridge phases
    got = P.dcc_decode(a, 2.0)
    assert got[0] == (3, [0b01110110], True) and got[1] == (0x7F, [0b10010000, 0x55], True), got


# ---------------------------------------------------------------- IR: SIRC, RC-6
def ir_run(words, div, cycles):
    chip = Chip()
    chip.load(0, prog("ir_tx.asm"), clkdiv_int=div, set_base=5, set_count=1, out_shr=1)
    chip.enable(1, restart=1)
    uo, _, _ = run(chip, 0, [(0, w) for w in words], cycles)
    cyc = 9 * div                                    # one carrier cycle = 9 ticks
    return P.ir_envelope(bit(uo, 0), cyc, 6 * div + 1)


def test_sony_sirc_on_ir_tx():
    """Sony SIRC (40 kHz, pulse width) on the existing IR transmitter: host data only."""
    for cmd, addr in ((0x15, 0x01), (0x7F, 0x1F), (0x00, 0x10)):
        env = ir_run(P.sirc_words(cmd, addr), 2, 2 * 9 * (24 * 50))
        assert P.sirc_decode(env) == (cmd, addr), env


def test_rc6_on_ir_tx():
    """Philips RC-6 mode 0 (36 kHz, Manchester with a double-width trailer bit)."""
    for addr, cmd, tog in ((0x00, 0x0C, 0), (0x5A, 0xA5, 1)):
        env = ir_run(P.rc6_words(addr, cmd, tog), 2, 2 * 9 * (16 * 60))
        assert P.rc6_decode(env) == (addr, cmd, tog), env


# ---------------------------------------------------------------- PDM microphone
def test_pdm_microphone():
    """Every bit the microphone model puts out is captured, in order, 32 per RX word; the
    decimated signal is the sine that was modulated."""
    div = 4
    chip = Chip()
    chip.load(2, prog("pdm_mic.asm"), clkdiv_int=div, side_base=6, in_base=0, in_shr=1,
              autopush=1, push_thresh=0)
    chip.enable(4, restart=4)
    mic = P.PdmMic(freq_per_clock=1 / 256.0)
    state = {"ui": 0}

    def dev(chip_, cyc):
        state["ui"] = mic.step((chip_.outputs()[0] >> 1) & 1) << 3
        return state["ui"], 0
    _, _, rx = run(chip, 2, [], 2 * div * 32 * 40, device=dev, rx_eng=2)
    got = [(w >> i) & 1 for w in rx for i in range(32)]
    assert len(rx) >= 38 and got == mic.sent[:len(got)], "captured bits differ"
    pcm = P.pdm_to_pcm(got, 32)
    assert max(pcm) > 0.4 and min(pcm) < -0.4


# ---------------------------------------------------------------- HD44780 LCD
def test_hd44780_text():
    """Power-on init in 4-bit mode, clear, two lines of text, checked by the controller
    model (including E pulse width and every instruction's execution time)."""
    div = 2                                         # tick = 2 clocks; 1 clock = 500 ns
    chip = Chip()
    chip.load(1, prog("hd44780.asm"), clkdiv_int=div, out_base=5, out_count=5, side_base=10,
              out_shr=1)
    chip.enable(2, restart=2)
    lcd = P.Hd44780(ns_per_sample=500)
    words = [P.hd44780_word(0x30, single=True)] * 3 + [P.hd44780_word(0x20, single=True)]
    words += [P.hd44780_word(b) for b in (0x28, 0x0C, 0x06, 0x01)]
    words += [P.hd44780_word(ord(c), rs=1) for c in "Chameleon ASIC"]
    words += [P.hd44780_word(0xC0)] + [P.hd44780_word(ord(c), rs=1) for c in "3 engines 32 bit"]

    def dev(chip_, cyc):
        uo = chip_.outputs()[0]
        lcd.step((uo >> 5) & 1, (uo >> 4) & 1, uo & 0xF)
        return 0, 0
    run(chip, 1, [(0, w) for w in words], div * 2 * (60 * 45 + 3300), device=dev)
    assert lcd.display_on and lcd.lines2 and not lcd.mode8
    assert lcd.text(0).rstrip() == "Chameleon ASIC" and lcd.text(1) == "3 engines 32 bit", \
        (lcd.text(0), lcd.text(1))


# ---------------------------------------------------------------- Qi, S/PDIF
def bits_words(bits):
    bits = list(bits) + [0] * (-len(bits) % 32)
    return [sum(bits[j + i] << i for i in range(32)) for j in range(0, len(bits), 32)]


def test_qi_packets():
    """Qi packets (signal strength, end power transfer) in differential bi-phase."""
    div = 2
    pkts = [(0x01, [0x7F]), (0x02, [0x01]), (0x03, [0xF6])]
    for hdr, msg in pkts:
        chip = Chip()
        chip.load(0, prog("qi_tx.asm"), clkdiv_int=div, out_base=5, out_count=1,
                  out_shr=1, autopull=1, pull_thresh=0)
        chip.enable(1, restart=1)
        b = P.qi_packet_bits(hdr, msg)
        uo, _, _ = run(chip, 0, [(0, w) for w in [len(b) - 1] + bits_words(b)],
                       8 * div * (len(b) + 4))
        assert P.qi_decode(bit(uo, 0), 4 * div) == (hdr, msg)


def test_spdif_frames():
    """48 kHz-style S/PDIF: B / M / W preambles, 20-bit samples, parity, transitions at every
    bit boundary, across many frames with no gap."""
    div = 2
    chip = Chip()
    chip.load(0, prog("spdif_tx.asm"), clkdiv_int=div, out_base=5, out_count=1, out_shr=1,
              autopull=1, pull_thresh=0)
    chip.enable(1, restart=1)
    frames = [((k * 0x1357) & 0xFFFFF, (0xFFFFF - k * 0x2468) & 0xFFFFF) for k in range(12)]
    frames[3] = (0, 0xFFFFF)
    words = P.spdif_stream(frames)
    uo, _, _ = run(chip, 0, [(0, w) for w in words], 2 * 64 * 4 * div * len(frames) + 400)
    got = P.spdif_decode(bit(uo, 0), 4 * div)
    exp = []
    for k, (l, r) in enumerate(frames):
        exp += [("B" if k == 0 else "M", 0, l, 0, 0, 0), ("W", 0, r, 0, 0, 0)]
    assert got[:len(exp)] == exp, got[:4]


# ---------------------------------------------------------------- SD card command line
def test_sd_card_commands():
    """CMD0 (no response), CMD8 (R7), CMD55 + ACMD41 (R1, R3) to the SD card model, which
    checks every command's CRC-7; the program checks the responses' CRC-7 in hardware."""
    div = 2
    chip = Chip()
    chip.load(0, prog("sd_cmd.asm"), clkdiv_int=div, side_base=5, out_base=12, out_count=1,
              set_base=12, set_count=1, in_base=12, jmp_pin=12, out_shr=0, in_shr=0,
              crc_poly=0x09, crc_width=7, crc_init=0)
    chip.enable(1, restart=1)
    card = P.SdCard()
    cmds = [(0, 0, 0), (8, 0x1AA, 1), (55, 0, 1), (41, 0x40300000, 1)]
    feed, t = [], 0
    for idx, arg, resp in cmds:
        feed += [(t, ((0x40 | idx) << 24) | (resp << 23)), (t, arg)]
        t += 4 * div * 130
    state = {"line": 1}

    def dev(chip_, cyc):
        uo, uio_out, uio_oe = chip_.outputs()
        d = card.step(uo & 1, state["line"])
        state["line"] = (uio_out & 1) if uio_oe & 1 else (1 if d is None else d)
        return 0, state["line"]
    _, _, rx = run(chip, 0, feed, t + 400, device=dev, rx_eng=0)
    assert card.cmds == [(i, a) for i, a, _ in cmds], card.cmds
    assert P.crc7(P.sd_cmd_bits(0, 0)[:40]) << 1 | 1 == 0x95          # well-known CMD0 CRC
    assert P.crc7(P.sd_cmd_bits(8, 0x1AA)[:40]) << 1 | 1 == 0x87      # and CMD8's
    r = [rx[k:k + 4] for k in range(0, len(rx), 4)]
    assert len(r) == 3, rx
    (h7, c7, e7, k7), (h1, c1, e1, k1), (h3, c3, e3, k3) = r
    assert h7 >> 24 == 8 and c7 == 0x1AA and k7 == e7 >> 1 and e7 & 1, r[0]   # R7, CRC ok
    assert h1 >> 24 == 55 and c1 == 0x120 and k1 == e1 >> 1, r[1]              # R1, CRC ok
    assert h3 >> 24 == 0x3F and c3 == 0x80FF8000 and e3 == 0xFF, r[2]          # R3: no CRC


# ---------------------------------------------------------------- BiSS-C
def test_biss_c_reads():
    """Position reads from the BiSS-C encoder model; the CRC-6 computed in the CRC unit
    matches the encoder's for good frames and differs for a corrupted one."""
    div = 2
    results = []
    for pos, n, corrupt in ((0x2ABCDE, 24, False), (0x1FFFF, 17, False),
                            (0xDEADBEEF, 32, False), (0x123456, 24, True)):
        chip = Chip()
        chip.load(1, prog("biss_c.asm"), clkdiv_int=div, side_base=5, in_base=0, jmp_pin=0,
                  in_shr=0, crc_snoop_in=1, crc_poly=0x03, crc_width=6, crc_init=0)
        chip.enable(2, restart=2)
        enc = P.BissEncoder(pos, n, corrupt=corrupt)
        state = {"slo": 1}

        def dev(chip_, cyc):
            state["slo"] = enc.step(chip_.outputs()[0] & 1)
            return state["slo"] << 3, 0
        _, _, rx = run(chip, 1, [(0, n - 1)], 4 * div * (n + 30), device=dev, rx_eng=1)
        assert len(rx) == 3, rx
        position, ew_crc, computed = rx
        results.append((position, ew_crc >> 6, computed == (~ew_crc) & 0x3F))
    assert results == [(0x2ABCDE, 3, True), (0x1FFFF, 3, True), (0xDEADBEEF, 3, True),
                       (0x123456, 3, False)], results


# ---------------------------------------------------------------- HDMI-CEC
def test_hdmi_cec_messages():
    """Image View On to the TV (logical address 0: acknowledged), then Standby to an absent
    device 5 (not acknowledged); the follower model checks every timing."""
    div = 2                                         # tick = 2 samples -> 25 us per sample
    chip = Chip()
    chip.load(0, prog("hdmi_cec.asm"), clkdiv_int=div, set_base=12, set_count=1,
              in_base=12, out_shr=1, in_shr=1)
    chip.enable(1, restart=1)
    tv = P.CecFollower(addr=0, us=25)
    m1, m2 = [0x40, 0x04], [0x45, 0x36]
    feed = [(0, w) for w in P.cec_words(m1)] + [(3000, w) for w in P.cec_words(m2)]
    state = {"line": 1}

    def dev(chip_, cyc):
        _, uio_out, uio_oe = chip_.outputs()
        line = 0 if ((uio_oe & 1) and not (uio_out & 1)) or tv.drive_low() else 1
        tv.step(line)
        return 0, line
    _, _, rx = run(chip, 0, feed, 6000, device=dev, rx_eng=0)
    assert tv.messages == [m1, m2], tv.messages
    acks = [w >> 31 for w in rx]
    assert acks == [0, 0, 1, 1], acks                        # TV acks, device 5 is absent


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print("PASS", name)
            except Exception as e:                                    # noqa: BLE001
                fails += 1
                print("FAIL", name, repr(e)[:300])
    sys.exit(1 if fails else 0)
