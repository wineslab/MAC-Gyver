#!/usr/bin/env python3
"""Resample BLER curves with adaptive step size and trial count.

For MCS indices that got poor sigmoid fits, this script collects denser
data through the waterfall using point-by-point dlsim runs with:
  - Fine steps (0.05 dB) through the steep waterfall region
  - High trial counts (10k-30k) in the low-BLER tail
  - Adaptive stopping (3 consecutive BLER=0 points)

Reads existing params CSV to locate each waterfall, then replaces the
CSV with higher-quality data.  Safe to run multiple instances in parallel
for different MCS ranges (2-3 concurrent dlsim is fine).

Usage:
    # Resample specific MCS:
    python3 resample_bler_curves.py --mcs 10 11 12 13 17 19 24

    # Parallel (in separate terminals):
    python3 resample_bler_curves.py --mcs 10 11 12 &
    python3 resample_bler_curves.py --mcs 13 17 19 24 &

    # Then re-fit:
    python3 fit_bler_curves.py --input-dir openair2/MAC_EMULATOR/bler_curves/dl --mcs-table 0
"""

import argparse
import subprocess
import re
import os
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
DEFAULT_DLSIM = REPO_ROOT / "cmake_targets/ran_build/build/nr_dlsim"
DEFAULT_DIR = SCRIPT_DIR.parent / "dl"


def run_point(dlsim_cmd, mcs, mcs_table, snr, n_trials, num_rbs,
              numerology, ldpc_iter, num_layers):
    """Run dlsim at a single SNR point, return BLER or None."""
    cmd = [
        dlsim_cmd,
        "-e", str(mcs),
        "-q", str(mcs_table),
        "-s", f"{snr:.2f}",
        "-S", f"{snr + 0.19:.2f}",
        "-n", str(n_trials),
        "-R", str(num_rbs),
        "-m", str(numerology),
        "-I", str(ldpc_iter),
        "-x", str(num_layers),
        "-t", "100",
    ]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    except subprocess.TimeoutExpired:
        return None
    except Exception:
        return None

    pattern = re.compile(
        r"Channel BLER \((-?\d+\.\d*(?:[eE][+-]?\d+)?)")
    for line in result.stdout.splitlines():
        m = pattern.search(line)
        if m:
            return float(m.group(1))
    return None


def load_params(params_path, mcs):
    """Load (a, b, c) for a given MCS from params CSV. Returns b or None."""
    if not os.path.exists(params_path):
        return None
    with open(params_path) as f:
        for line in f.readlines()[1:]:
            parts = line.strip().split(";")
            if len(parts) >= 3 and int(parts[0]) == mcs:
                return float(parts[2])  # b = midpoint
    return None


def resample_mcs(dlsim_cmd, mcs, mcs_table, b_hint, output_dir,
                 num_rbs, numerology, ldpc_iter, num_layers):
    """Adaptively resample one MCS curve."""
    print(f"\n{'='*60}", flush=True)
    print(f"MCS {mcs} (table {mcs_table}): resampling around b={b_hint:+.1f} dB",
          flush=True)

    # Start 2 dB below the midpoint (should be deep in BLER=1.0 territory)
    snr_start = b_hint - 2.0
    snr = snr_start
    snr_max = b_hint + 5.0  # don't go more than 5 dB past midpoint

    results = []
    zero_count = 0
    prev_bler = 1.0

    while snr <= snr_max and zero_count < 3:
        # Stop if we're deep in the noise floor
        if prev_bler < 1e-3:
            print(f"  Stopping: BLER below 1e-3 (noise floor)", flush=True)
            break

        # Adaptive trial count based on where we expect to be
        if prev_bler > 0.1:
            trials = 3000
        else:
            trials = 10000

        bler = run_point(dlsim_cmd, mcs, mcs_table, snr, trials,
                         num_rbs, numerology, ldpc_iter, num_layers)

        if bler is None:
            print(f"  SNR {snr:+6.2f}  FAILED ({trials} trials) — skipping",
                  flush=True)
            snr += 0.1
            continue

        results.append((snr, bler))

        # Visual indicator
        bar_len = 25
        filled = int(bar_len * (1 - bler))
        bar = '#' * filled + '.' * (bar_len - filled)
        trials_k = f"{trials//1000}k"
        print(f"  SNR {snr:+6.2f}  BLER {bler:.4e}  |{bar}|  {trials_k}",
              flush=True)

        # Track consecutive zeros for stopping
        if bler == 0:
            zero_count += 1
        else:
            zero_count = 0

        # Adaptive step size based on current BLER
        if bler >= 0.9:
            step = 0.20   # flat region, coarse steps
        elif bler >= 0.001:
            step = 0.05   # waterfall, fine steps
        else:
            step = 0.20   # deep tail, coarser again

        prev_bler = bler if bler > 0 else prev_bler
        snr += step

    # Merge with existing CSV: new points override old at same SNR
    csv_path = os.path.join(output_dir, f"table{mcs_table}_mcs{mcs}.csv")
    merged = {f"{s:.2f}": b for s, b in results}  # new data keyed by SNR string
    if os.path.exists(csv_path):
        with open(csv_path) as f:
            for line in f.readlines()[1:]:
                parts = line.strip().split(";")
                if len(parts) == 2:
                    snr_key = f"{float(parts[0]):.2f}"
                    if snr_key not in merged:  # keep old point only if no new one
                        merged[snr_key] = float(parts[1])
    results = sorted([(float(k), v) for k, v in merged.items()])
    with open(csv_path, "w") as f:
        f.write("SNR;BLER\n")
        for s, b in results:
            f.write(f"{s:.2f};{b:.6e}\n")

    n_waterfall = sum(1 for _, b in results if 0 < b < 1)
    snr_10 = next((f"{s:+.1f}" for s, b in results if b <= 0.1), "n/a")
    print(f"MCS {mcs}: {len(results)} points ({n_waterfall} in waterfall), "
          f"BLER<=10% at {snr_10} dB -> {csv_path}", flush=True)
    return True


def main():
    parser = argparse.ArgumentParser(
        description="Resample BLER curves with adaptive resolution")
    parser.add_argument("--dlsim-cmd", default=str(DEFAULT_DLSIM))
    parser.add_argument("--dir", default=str(DEFAULT_DIR),
                        help="BLER curves directory (default: openair2/MAC_EMULATOR/bler_curves/dl)")
    parser.add_argument("--mcs-table", type=int, default=0)
    parser.add_argument("--mcs", type=int, nargs="+", required=True,
                        help="MCS indices to resample (e.g. --mcs 10 11 17)")
    parser.add_argument("--num-rbs", type=int, default=106)
    parser.add_argument("--numerology", type=int, default=1)
    parser.add_argument("--ldpc-iter", type=int, default=10)
    parser.add_argument("--num-layers", type=int, default=1)
    args = parser.parse_args()

    params_path = os.path.join(args.dir, f"table{args.mcs_table}_params.csv")

    print(f"=== Adaptive BLER resampling ===")
    print(f"  MCS:     {args.mcs}")
    print(f"  Table:   {args.mcs_table}")
    print(f"  Config:  {args.num_rbs} RBs, mu={args.numerology}, "
          f"{args.ldpc_iter} LDPC iter")
    print(f"  Steps:   0.20 dB (BLER>0.9), 0.05 dB (waterfall), "
          f"0.20 dB (tail)")
    print(f"  Trials:  3k (BLER>0.1), 10k (BLER<0.1), stop at 1e-3")

    failed = []
    for mcs in args.mcs:
        b_hint = load_params(params_path, mcs)
        if b_hint is None:
            print(f"\nMCS {mcs}: no existing params — using binary search")
            # Fallback: rough binary search for midpoint
            b_hint = 0.0  # will be adjusted
            for probe_snr in range(-5, 30, 2):
                bler = run_point(args.dlsim_cmd, mcs, args.mcs_table,
                                 float(probe_snr), 200, args.num_rbs,
                                 args.numerology, args.ldpc_iter,
                                 args.num_layers)
                if bler is not None and bler < 0.5:
                    b_hint = float(probe_snr)
                    break

        ok = resample_mcs(args.dlsim_cmd, mcs, args.mcs_table, b_hint,
                          args.dir, args.num_rbs, args.numerology,
                          args.ldpc_iter, args.num_layers)
        if not ok:
            failed.append(mcs)

    print(f"\n=== Done: {len(args.mcs) - len(failed)}/{len(args.mcs)} OK ===")
    if failed:
        print(f"  Failed: {failed}")
    print(f"\nNext: re-fit with:")
    print(f"  python3 openair2/MAC_EMULATOR/bler_curves/scripts/fit_bler_curves.py "
          f"--input-dir {args.dir} --mcs-table {args.mcs_table}")

    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
