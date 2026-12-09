# SPDX-FileCopyrightText: © 2026 Hashin Israq
# SPDX-License-Identifier: Apache-2.0
"""Mutation testing: put one deliberate bug at a time into the RTL and check that the
test suites catch it (a "killed" mutant). The source is always restored.

Run:  python3 verif/mutate.py              (all mutants, about 1-2 minutes each)
      python3 verif/mutate.py 3 7          (only mutants 3 and 7)
Writes verif/mutation_report.md.
"""
import os
import subprocess
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# (file, original text, mutated text, what the bug is, suites to run)
CORE, FULL = ("verif",), ("verif", "test")
MUTANTS = [
    ("src/cham_engine.v", "wire fast     = adv && pt_hit && (ir_jmpa || !take);",
     "wire fast     = adv && (ir_jmpa || !take);",
     "fetch: prefetched word used without checking its address", CORE),
    ("src/cham_engine.v", "if (!exec_valid) late <= (due || late) && !ready;",
     "late <= 1'b0;", "fetch: an issue due during a refill is dropped", CORE),
    ("src/cham_engine.v", "if (host_wr)                       fst <= F_EMPTY;",
     "if (1'b0)                          fst <= F_EMPTY;",
     "fetch: an IMEM write does not empty the pipeline", CORE),
    ("src/cham_engine.v", "    end else if (exec_valid) begin                        // restore",
     "    end else if (1'b0) begin                        // restore",
     "EXEC: program instruction not restored", CORE),
    ("src/cham_engine.v", "x_zero <= (n_x == 32'h0);", "x_zero <= (x == 32'h0);",
     "JMP !x / x--: zero flag from the old X", CORE),
    ("src/cham_engine.v", "if (sel == 4'd2) n_x = x - 32'h1;", "if (sel == 4'd2) n_x = x;",
     "JMP x--: no decrement", CORE),
    ("src/cham_engine.v", "wire   rx_can_push = (rx_cnt != 3'd4);",
     "wire   rx_can_push = (rx_cnt != 3'd3);", "RX FIFO: only 3 entries usable", CORE),
    ("src/cham_engine.v", "wire tx_push_ok = txf_push && (!txf_full || tx_pop);",
     "wire tx_push_ok = txf_push;", "TX FIFO: write into a full FIFO accepted", CORE),
    ("src/cham_engine.v", "end else if (autopull && osr_cnt >= pull_t) begin",
     "end else if (autopull && osr_cnt > pull_t) begin", "autopull one bit late", CORE),
    ("src/cham_engine.v", "wire [7:0]  seq_pc    = (pc == wrap_top) ? wrap_bottom : pc + 8'd1;",
     "wire [7:0]  seq_pc    = pc + 8'd1;", "wrap ignored", CORE),
    ("src/cham_engine.v", "wire [31:0] crc_poly_al = (crc_poly & crc_mask) << crc_sh;",
     "wire [31:0] crc_poly_al = ((crc_poly & crc_mask) << crc_sh) ^ 32'h1;",
     "CRC: wrong polynomial bit", CORE),
    ("src/cham_core.v", "if (e_out_own[20*e + p]) pin_val[p] = e_out_val[20*e + p];",
     "if (e_out_own[20*e + p] && pin_val[p] == 1'b0) pin_val[p] = e_out_val[20*e + p];",
     "pins: a lower engine's 1 wins over a higher engine", CORE),
    ("src/cham_core.v", "        .pins_in    (sync2),", "        .pins_in    (sync1),",
     "inputs: one synchronizer stage missing", CORE),
    ("src/cham_host_spi.v", "h_valid <= (cmd == RD_RXF) ? rx_ok : 1'b1;", "h_valid <= 1'b1;",
     "SPI: RD_RXF pops a word that arrived during the read", FULL),
    ("src/cham_host_spi.v",
     "if (cmd == WR_IMEM || cmd == WR_CFG || cmd == RD_DBG) addr <= addr + 9'd1;",
     "if (cmd == WR_IMEM || cmd == RD_DBG) addr <= addr + 9'd1;",
     "SPI: no auto-increment in WR_CFG bursts", FULL),
]


def run_suite(d):
    env = dict(os.environ, SEEDS=os.environ.get("SEEDS", "4"), PWD=os.path.join(ROOT, d))
    subprocess.run(["rm", "-rf", "sim_build", "results.xml"], cwd=os.path.join(ROOT, d))
    r = subprocess.run(["make"], cwd=os.path.join(ROOT, d), env=env,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    out = r.stdout
    ok = "FAIL=0" in out
    return ok, out


def main(sel):
    rows, killed = [], 0
    todo = [(i, m) for i, m in enumerate(MUTANTS, 1) if not sel or i in sel]
    for i, (f, old, new, what, suites) in todo:
        path = os.path.join(ROOT, f)
        src = open(path).read()
        assert src.count(old) == 1, f"mutant {i}: original text not found once in {f}"
        t0 = time.time()
        try:
            open(path, "w").write(src.replace(old, new))
            caught_by = []
            for d in suites:
                ok, out = run_suite(d)
                if not ok:
                    failed = sorted({t.split(".")[-1] for ln in out.splitlines()
                                     if " FAIL " in ln for t in ln.split()
                                     if "." in t and t.split(".")[-1].startswith("test_")})
                    caught_by.append(f"{d}: {', '.join(failed) or 'build / run error'}")
                    break
        finally:
            open(path, "w").write(src)
        status = "killed" if caught_by else "SURVIVED"
        killed += bool(caught_by)
        rows.append((i, what, f, status, "; ".join(caught_by)))
        print(f"{i:2d} {status:8s} {what}  ({time.time() - t0:.0f} s) {'; '.join(caught_by)}",
              flush=True)
    with open(os.path.join(ROOT, "verif", "mutation_report.md"), "w") as fh:
        fh.write("# Mutation testing report\n\n")
        fh.write(f"{killed} of {len(rows)} mutants killed (SEEDS={os.environ.get('SEEDS', '4')}).\n\n")
        fh.write("| # | Deliberate bug | File | Result | Caught by |\n|---|---|---|---|---|\n")
        for r in rows:
            fh.write("| " + " | ".join(str(x) for x in r) + " |\n")
    print(f"{killed} of {len(rows)} killed")
    return 0 if killed == len(rows) else 1


if __name__ == "__main__":
    sys.exit(main({int(a) for a in sys.argv[1:]}))
