#!/usr/bin/env python3
"""Adaptive resampling of one UL BLER curve using nr_ulsim.

Reads the existing (PRB, MCS) CSV to locate the waterfall, then re-sweeps it
with adaptive step size and trial count:
  - 0.20 dB step in the flat top (BLER ≥ 0.9), 3k trials
  - 0.05 dB step through the waterfall, 3k–10k trials
  - 0.20 dB step into the tail with 10k trials; stop at BLER < 1e-3
    or after 3 consecutive zeros

New points override existing CSV entries at the same SNR; other points are
kept.  This is the UL mirror of resample_bler_curves.py.

CP-OFDM only (no -Z).  Carrier RBs fixed at 106 by default; PUSCH allocation
is set via --num-rbs.  See generate_bler_curves_ul.py for the rationale.

Usage (single curve):
    python3 resample_bler_curves_ul.py \\
        --ulsim-cmd ./cmake_targets/ran_build/build/nr_ulsim \\
        --csv-dir openair2/MAC_EMULATOR/bler_curves/ul/rb50 \\
        --mcs 24 --num-rbs 50
"""

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
DEFAULT_ULSIM = REPO_ROOT / "cmake_targets/ran_build/build/nr_ulsim"
DEFAULT_CARRIER_RBS = 106


def run_ulsim_point(ulsim_cmd, mcs, mcs_table, snr, n_trials, num_rbs,
                    numerology, ldpc_iter, num_layers, carrier_rbs):
    """Run nr_ulsim at a single SNR point, return BLER or None."""
    cmd = [
        ulsim_cmd,
        "-m", str(mcs),                  # ulsim: MCS
        "-q", str(mcs_table),
        "-s", f"{snr:.2f}",
        "-S", f"{snr + 0.19:.2f}",
        "-n", str(n_trials),
        "-R", str(carrier_rbs),          # carrier N_RB (must be a valid OAI BW)
        "-r", str(num_rbs),              # PUSCH allocation
        "-u", str(numerology),
        "-I", str(ldpc_iter),
        "-W", str(num_layers),
        "-t", "100",
    ]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    except subprocess.TimeoutExpired:
        return None
    except Exception:
        return None

    pattern = re.compile(r"Channel BLER \((-?\d+\.\d*(?:[eE][+-]?\d+)?)")
    for line in result.stdout.splitlines():
        m = pattern.search(line)
        if m:
            return float(m.group(1))
    return None


def load_existing_csv(csv_path):
    """Return list of (snr, bler) tuples; empty if file missing."""
    if not os.path.exists(csv_path):
        return []
    out = []
    with open(csv_path) as f:
        for line in f.readlines()[1:]:
            parts = line.strip().split(";")
            if len(parts) == 2:
                try:
                    out.append((float(parts[0]), float(parts[1])))
                except ValueError:
                    continue
    return out


def estimate_midpoint(existing):
    """Pick the SNR where BLER first drops below ~0.5 — close enough to the
    Richards midpoint b to seed the adaptive sweep."""
    for snr, bler in sorted(existing):
        if bler < 0.5:
            return snr
    return None


def resample_curve(ulsim_cmd, mcs, mcs_table, num_rbs, numerology, ldpc_iter,
                   num_layers, carrier_rbs, csv_dir):
    csv_path = os.path.join(csv_dir, f"table{mcs_table}_mcs{mcs}.csv")
    existing = load_existing_csv(csv_path)
    if not existing:
        print(f"  no existing CSV at {csv_path} — skipping", flush=True)
        return False

    b_hint = estimate_midpoint(existing)
    if b_hint is None:
        # Curve never crossed 0.5 in existing data — start from highest SNR seen
        b_hint = max(s for s, _ in existing)
    print(f"  midpoint hint: {b_hint:+.2f} dB (from existing CSV)", flush=True)

    snr = b_hint - 2.0
    snr_max = b_hint + 5.0
    results = []
    zero_count = 0
    prev_bler = 1.0

    while snr <= snr_max and zero_count < 3:
        if prev_bler < 1e-3:
            print(f"  stopping: BLER below 1e-3 (noise floor)", flush=True)
            break

        trials = 3000 if prev_bler > 0.1 else 10000

        bler = run_ulsim_point(ulsim_cmd, mcs, mcs_table, snr, trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               carrier_rbs)
        if bler is None:
            print(f"  SNR {snr:+6.2f}  FAILED ({trials} trials) — step + continue",
                  flush=True)
            snr += 0.10
            continue

        results.append((snr, bler))
        bar_len = 25
        filled = int(bar_len * max(0.0, 1 - bler))
        bar = '#' * filled + '.' * (bar_len - filled)
        print(f"  SNR {snr:+6.2f}  BLER {bler:.4e}  |{bar}|  "
              f"{trials//1000}k trials", flush=True)

        if bler == 0:
            zero_count += 1
        else:
            zero_count = 0
            prev_bler = bler

        # Adaptive step
        if bler >= 0.9:
            step = 0.20
        elif bler >= 0.001:
            step = 0.05
        else:
            step = 0.20
        snr += step

    # Merge new points over existing.
    # New (high-trial) points override old (3k-trial) at the same SNR.
    # Any old point ABOVE the resample's highest visited SNR is dropped — the
    # resample stopped because BLER had become essentially zero, so noisy old
    # tail points there (e.g., 1-error-in-3000 = 3e-4 outliers) are wrong and
    # would pollute the curve.  Old points BELOW the resample's range are
    # kept (deep BLER=1 territory, statistically clean).
    merged = {f"{s:.2f}": b for s, b in results}
    max_resample_snr = max((s for s, _ in results), default=None)
    for s, b in existing:
        if max_resample_snr is not None and s > max_resample_snr:
            continue  # drop noisy tail beyond resample's stopping point
        key = f"{s:.2f}"
        if key not in merged:
            merged[key] = b
    final = sorted((float(k), v) for k, v in merged.items())
    with open(csv_path, "w") as f:
        f.write("SNR;BLER\n")
        for s, b in final:
            f.write(f"{s:.2f};{b:.6e}\n")

    n_water = sum(1 for _, b in final if 0 < b < 1)
    snr_10 = next((f"{s:+.1f}" for s, b in final if b <= 0.1), "n/a")
    print(f"  rb{num_rbs} mcs{mcs}: {len(final)} pts ({n_water} in waterfall), "
          f"BLER≤10% at {snr_10} dB -> {csv_path}", flush=True)
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--ulsim-cmd", default=str(DEFAULT_ULSIM))
    ap.add_argument("--csv-dir", required=True,
                    help="Directory holding table{N}_mcs{M}.csv (per-PRB dir)")
    ap.add_argument("--mcs", type=int, required=True)
    ap.add_argument("--mcs-table", type=int, default=0)
    ap.add_argument("--num-rbs", type=int, required=True,
                    help="PUSCH allocation size in RBs")
    ap.add_argument("--carrier-rbs", type=int, default=DEFAULT_CARRIER_RBS)
    ap.add_argument("--numerology", type=int, default=1)
    ap.add_argument("--ldpc-iter", type=int, default=10)
    ap.add_argument("--num-layers", type=int, default=1)
    args = ap.parse_args()

    print(f"=== UL resample rb{args.num_rbs} mcs{args.mcs} ===", flush=True)
    ok = resample_curve(args.ulsim_cmd, args.mcs, args.mcs_table,
                        args.num_rbs, args.numerology, args.ldpc_iter,
                        args.num_layers, args.carrier_rbs, args.csv_dir)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
