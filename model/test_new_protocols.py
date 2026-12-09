# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Protocols new in Chameleon (not in v1), on the golden model, checked with independent
decoders. Run: python3 model/test_new_protocols.py"""
import os
import sys
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from asm import assemble                                              # noqa: E402
from sim import Chip, WR_TXF                                          # noqa: E402
from protocols import (usb_packet, usb_ls_decode, usb_fs_words, usb_stuffed_bits,  # noqa: E402
                       crc32_frame_words, clocked_frames)

HERE = os.path.dirname(os.path.abspath(__file__))


def prog(name):
    with open(os.path.join(HERE, "..", "programs", name)) as f:
        return assemble(f.read())


def run(chip, eng, feed, cycles):
    """feed: [(cycle, word)], written while the TX FIFO has room. Returns uo per clock."""
    pend, levels = list(feed), []
    for cyc in range(cycles):
        levels.append(chip.outputs()[0])
        while pend and pend[0][0] <= cyc and len(chip.eng[eng].txf) < 4:
            chip.host(WR_TXF, eng, 0, pend.pop(0)[1])
        chip.step()
    assert not pend, "words left unsent"
    return levels


USB_FS = dict(clkdiv_int=1, out_base=5, set_base=5, set_count=2, out_shr=1, autopull=1,
              pull_thresh=0, linecode=2, stuff_n=6, lc_diff=1)


def test_usb_fs_stuffing_count():
    assert usb_stuffed_bits([0xFF]) == 9                  # 6 ones, stuff, 2 ones
    assert usb_stuffed_bits([0x3F]) == 9                  # stuff after the last data bit
    assert usb_stuffed_bits([0x80, 0x00]) == 16


def test_usb_fs_tx():
    """12 Mbit/s at f_clk 48 MHz, CLKDIV 1 (4 clocks per bit): token, handshake and data
    packets with stuffing, decoded by the independent USB receiver (D+ / D- swapped for
    full speed). Every packet is written whole before its header is consumed."""
    chip = Chip()
    chip.load(0, prog("usb_fs_tx.asm"), **USB_FS)
    chip.enable(0b001, restart=0b001)
    pkts = [usb_packet(0x9) + [0x15, 0x30 | 0x08],          # IN token (addr, endp, CRC5 bits)
            usb_packet(0x2),                                 # ACK
            usb_packet(0x3, [0xFF, 0xFF, 0x7E, 0x00, 0x3F, 0x80])]  # DATA0, long 1-runs
    feed, t = [], 0
    for p in pkts:
        feed += [(t, w) for w in usb_fs_words(p)]
        t += 4 * (usb_stuffed_bits(p) + 3) + 40
    levels = run(chip, 0, feed, t + 40)
    got = usb_ls_decode([(v & 1, (v >> 1) & 1) for v in levels[2:]], cpb=4)
    assert [p for p, _ in got] == [p[1:] for p in pkts], got
    assert all(1.5 <= eop <= 2.5 for _, eop in got), got


CRC_FRAME = dict(clkdiv_int=1, out_base=5, out_count=1, side_base=6, set_base=7,
                 set_count=1, out_shr=1, autopull=1, pull_thresh=0, crc_poly=0x04C11DB7,
                 crc_init=0xFFFFFFFF, crc_width=0)


def test_crc32_frame_tx():
    """Hardware CRC-32 trailer equals zlib.crc32 (Ethernet FCS) for several lengths,
    at CLKDIV 1 and 3."""
    for div in (1, 3):
        chip = Chip()
        chip.load(1, prog("crc32_frame_tx.asm"), **dict(CRC_FRAME, clkdiv_int=div))
        chip.enable(0b010, restart=0b010)
        payloads = [list(b"123456789"), [0x00] * 4, [0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03,
                                                     0x04, 0x05, 0x06, 0x07, 0x08]]
        feed, t = [], 0
        for p in payloads:
            feed += [(t, w) for w in crc32_frame_words(p)]
            t += div * 4 * (8 * len(p) + 40) + 60
        frames = clocked_frames(run(chip, 1, feed, t))
        assert len(frames) == len(payloads), frames
        for p, f in zip(payloads, frames):
            assert f[:-4] == p, (p, f)
            assert bytes(f[-4:]) == zlib.crc32(bytes(p)).to_bytes(4, "little"), (p, f)
            assert zlib.crc32(bytes(f)) == 0x2144DF1C                 # CRC-32 residue
    assert zlib.crc32(b"123456789") == 0xCBF43926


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
