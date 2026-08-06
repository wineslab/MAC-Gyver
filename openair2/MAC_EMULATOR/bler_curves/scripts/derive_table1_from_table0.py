#!/usr/bin/env python3
"""Derive table-1 (256QAM table, TS 38.214 Table 5.1.3.1-2) BLER curves
from the existing table-0 library where the MCS entries coincide.

For m = 0..19, 256QAM-table index m has exactly the same (Qm, R) as
64QAM-table index MAP2[m], hence the same TBS at any allocation width,
the same LDPC segmentation, and the same BLER waterfall. Those curves
are copied; no simulation needed. Indices 20..27 (Qm = 8) have no
table-0 counterpart and must be generated with nr_dlsim
(generate_bler_curves.py --mcs-table 1 --mcs-start 20 --mcs-stop 27),
then refit with fit_bler_curves.py --mcs-table 1.

Usage:
    python3 derive_table1_from_table0.py [--dl-dir .../bler_curves/dl]
"""
import argparse
import csv
import glob
import os
import shutil

# 256QAM-table index -> 64QAM-table index with identical (Qm, R)
MAP2 = {0: 0, 1: 2, 2: 4, 3: 6, 4: 8, 5: 11, 6: 12, 7: 13, 8: 14, 9: 15,
        10: 16, 11: 18, 12: 19, 13: 20, 14: 21, 15: 22, 16: 23, 17: 24,
        18: 25, 19: 26}

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DL = os.path.normpath(os.path.join(HERE, "..", "dl"))


def process_dir(d):
    params0 = os.path.join(d, "table0_params.csv")
    rows = {}
    header = "mcs;a;b;c;log_rmse"
    if os.path.exists(params0):
        with open(params0) as f:
            for r in csv.reader(f, delimiter=";"):
                if r and r[0].isdigit():
                    rows[int(r[0])] = r[1:]
                elif r:
                    header = ";".join(r)
    n_csv = n_par = 0
    for m, src_m in MAP2.items():
        src = os.path.join(d, f"table0_mcs{src_m}.csv")
        if os.path.exists(src):
            shutil.copyfile(src, os.path.join(d, f"table1_mcs{m}.csv"))
            n_csv += 1
    out = [f"{m};{';'.join(rows[src_m])}"
           for m, src_m in MAP2.items() if src_m in rows]
    if out:
        with open(os.path.join(d, "table1_params.csv"), "w") as f:
            f.write(header + "\n" + "\n".join(out) + "\n")
        n_par = len(out)
    return n_csv, n_par


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dl-dir", default=DEFAULT_DL)
    args = ap.parse_args()

    dirs = sorted(glob.glob(os.path.join(args.dl_dir, "rb*")))
    if not dirs:
        raise SystemExit(f"no rb* dirs under {args.dl_dir}")
    tot_csv = tot_par = 0
    for d in dirs:
        n_csv, n_par = process_dir(d)
        tot_csv += n_csv
        tot_par += n_par
    print(f"{len(dirs)} width dirs: copied {tot_csv} raw curves, "
          f"wrote {tot_par} params rows (table1 = 256QAM table, m 0..19)")
    print("m 20..27 still need nr_dlsim (generate_bler_curves.py "
          "--mcs-table 1 --mcs-start 20 --mcs-stop 27) + refit.")


if __name__ == "__main__":
    main()
