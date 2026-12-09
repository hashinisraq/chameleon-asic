# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Compare the Metal4 OBS band of an IHP SRAM LEF with the real Metal4 in its GDS.

The PDN step (librelane_plugin_sram_pdn.py) puts VPWR stripes on the macro's
VDD! / VDDARRAY! Metal4 columns. Those columns stop at y 38.825 (VDD!) and start again
at y 45.465 (VDDARRAY!); the LEF has an OBS rect on Metal4 at y 39.085 - 45.205 over
each column, so the IR-drop check (PSM-0043) reports every stripe as shorted there.
This script lists, for every column, the real Metal4 found in that gap in the GDS.

Usage (pip install klayout):
  python3 tools/check_sram_band.py <macro>.lef <macro>.gds
"""
import sys

import klayout.db as db


def lef_columns(path):
    cur = lay = None
    cols, band = set(), []
    for line in open(path):
        s = line.split()
        if s[:1] == ["PIN"]:
            cur = s[1]
        elif s[:1] == ["OBS"]:
            cur = "OBS"
        elif s[:1] == ["LAYER"]:
            lay = s[1]
        elif s[:1] == ["RECT"] and lay == "Metal4":
            x0, y0, x1, y1 = map(float, s[1:5])
            if cur == "VDDARRAY!":
                cols.add((x0, x1, y0))
            elif cur == "OBS" and 38.0 < y0 < 40.0:
                band.append((x0, y0, x1, y1))
    return sorted(cols), band


def main(lef, gds):
    cols, band = lef_columns(lef)
    ly = db.Layout()
    ly.read(gds)
    top, dbu = ly.top_cell(), ly.dbu
    idx = {(ly.get_info(i).layer, ly.get_info(i).datatype): i for i in ly.layer_indexes()}
    m4 = db.Region(top.begin_shapes_rec(idx[(50, 0)]))       # IHP Metal4 drawing = 50/0
    m4.merge()
    print(f"{top.name}: {len(cols)} VDDARRAY! columns, {len(band)} LEF OBS band rects")
    found = 0
    for x0, x1, y_arr in cols:
        gap = db.Region(db.Box(int(x0 / dbu), int(38.825 / dbu), int(x1 / dbu), int(y_arr / dbu)))
        real = m4 & gap
        covered = any(b[0] <= x0 and b[2] >= x1 for b in band)
        if real.count():
            found += 1
            print(f"  column x {x0:.2f}-{x1:.2f}: Metal4 in GDS: "
                  f"{[str(p.bbox().to_dtype(dbu)) for p in real.each()]}")
        elif not covered:
            print(f"  column x {x0:.2f}-{x1:.2f}: not under the OBS band")
    print(f"columns with real Metal4 in the gap y 38.825-{cols[0][2]}: {found} of {len(cols)}")
    return found


if __name__ == "__main__":
    sys.exit(1 if main(sys.argv[1], sys.argv[2]) else 0)
