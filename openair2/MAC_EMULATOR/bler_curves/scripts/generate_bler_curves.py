#!/usr/bin/env python3
"""Generate BLER vs SNR lookup tables using nr_dlsim.

For each MCS, binary-searches for the waterfall edges (where BLER
transitions from 1.0 and to 0.0), then sweeps that region at 0.2 dB
using dlsim's built-in sweep.  One MCS at a time (sequential).

Output files are named table{T}_mcs{M}.csv so macemu can load the
correct set based on the configured MCS table index.

Usage:
    python3 generate_bler_curves.py --dlsim-cmd ./cmake_targets/ran_build/build/nr_dlsim
    python3 generate_bler_curves.py --dlsim-cmd ./cmake_targets/ran_build/build/nr_dlsim --mcs-table 1
    python3 generate_bler_curves.py --dlsim-cmd ./cmake_targets/ran_build/build/nr_dlsim --mcs-start 9 --mcs-stop 9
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
DEFAULT_OUTPUT_DIR = SCRIPT_DIR.parent / "dl"


def run_dlsim_point(dlsim_cmd, mcs, snr, n_trials, num_rbs, numerology,
                    ldpc_iter, num_layers, mcs_table):
    """Run nr_dlsim at a single SNR point, return BLER."""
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
        "-t", "100",       # disable early stop (default stops at 70% throughput)
    ]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    except subprocess.TimeoutExpired:
        print(f"    TIMEOUT at SNR {snr:.1f}", flush=True)
        return None
    except Exception as e:
        print(f"    ERROR at SNR {snr:.1f}: {e}", flush=True)
        return None

    # dlsim may exit non-zero at very low SNR (MAC errors) but still
    # produce valid BLER output — parse regardless of exit code.
    pattern = re.compile(
        r"Channel BLER \((-?\d+\.\d*(?:[eE][+-]?\d+)?)")
    for line in result.stdout.splitlines():
        m = pattern.search(line)
        if m:
            return float(m.group(1))

    print(f"    NO OUTPUT at SNR {snr:.1f} (exit {result.returncode})",
          flush=True)
    for label, text in [("stdout", result.stdout), ("stderr", result.stderr)]:
        lines = text.strip().splitlines()[-15:]
        if lines:
            print(f"    --- {label} (last {len(lines)} lines) ---", flush=True)
            for line in lines:
                print(f"      {line}", flush=True)
    return None


def binary_search_edge(dlsim_cmd, mcs, target_bler, n_trials, num_rbs,
                       numerology, ldpc_iter, num_layers, mcs_table,
                       snr_low, snr_high, label):
    """Binary search to find SNR where BLER crosses target_bler.
    Returns SNR value, or None on failure."""
    print(f"  finding {label} (BLER≈{target_bler}) in "
          f"[{snr_low:+.1f}, {snr_high:+.1f}]", flush=True)

    for i in range(15):
        if snr_high - snr_low < 0.3:
            break
        snr_mid = (snr_low + snr_high) / 2.0
        bler = run_dlsim_point(dlsim_cmd, mcs, snr_mid, n_trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               mcs_table)
        if bler is None:
            return None

        arrow = "→" if bler > target_bler else "←"
        print(f"    [{i+1}] SNR {snr_mid:+6.1f}  BLER {bler:.3f} {arrow}",
              flush=True)

        if bler > target_bler:
            snr_low = snr_mid
        else:
            snr_high = snr_mid

    result = (snr_low + snr_high) / 2.0
    print(f"  {label}: {result:+.1f} dB", flush=True)
    return result


def run_dlsim_sweep(dlsim_cmd, mcs, snr_lo, snr_hi, n_trials, num_rbs,
                    numerology, ldpc_iter, num_layers, mcs_table):
    """Run dlsim's built-in sweep, return list of (snr, bler) tuples."""
    cmd = [
        dlsim_cmd,
        "-e", str(mcs),
        "-q", str(mcs_table),
        "-s", str(snr_lo),
        "-S", str(snr_hi),
        "-n", str(n_trials),
        "-R", str(num_rbs),
        "-m", str(numerology),
        "-I", str(ldpc_iter),
        "-x", str(num_layers),
        "-t", "100",       # disable early stop (default stops at 70% throughput)
    ]
    n_points = int((snr_hi - snr_lo) / 0.2) + 1
    print(f"  sweeping {snr_lo:+.1f} to {snr_hi:+.1f} dB "
          f"({n_points} pts × {n_trials} trials)", flush=True)

    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True)
    except Exception as e:
        print(f"  failed to start dlsim: {e}", flush=True)
        return []

    pattern = re.compile(
        r"SNR\s+(-?\d+\.\d+).*?Channel BLER \((-?\d+\.\d*(?:[eE][+-]?\d+)?)")

    results = []
    for line in proc.stdout:
        m = pattern.search(line)
        if m:
            snr = float(m.group(1))
            bler = float(m.group(2))
            results.append((snr, bler))
            n = len(results)
            bar_len = 20
            filled = int(bar_len * (1 - bler))
            bar = '█' * filled + '░' * (bar_len - filled)
            print(f"    SNR {snr:+6.1f}  BLER {bler:.4e}  "
                  f"|{bar}|  [{n}/{n_points}]", flush=True)

    proc.wait()
    if proc.returncode != 0:
        print(f"  (dlsim exited {proc.returncode} — "
              f"normal at low SNR)", flush=True)
    return results


def generate_mcs_curve(dlsim_cmd, mcs, mcs_table, probe_trials, sweep_trials,
                       num_rbs, numerology, ldpc_iter, num_layers, output_dir):
    """Generate BLER curve for one MCS."""
    print(f"\nMCS {mcs:2d} (table {mcs_table}): locating waterfall", flush=True)

    # Phase 1: binary search for upper edge (BLER drops below 0.99)
    upper = binary_search_edge(dlsim_cmd, mcs, 0.99, probe_trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               mcs_table,
                               snr_low=-10.0, snr_high=30.0,
                               label="upper edge")
    if upper is None:
        print(f"MCS {mcs:2d}: FAILED (upper edge)", flush=True)
        return False

    # Phase 2: binary search for lower edge (BLER drops below 0.01)
    lower = binary_search_edge(dlsim_cmd, mcs, 0.01, probe_trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               mcs_table,
                               snr_low=upper - 1.0, snr_high=upper + 10.0,
                               label="lower edge")
    if lower is None:
        print(f"MCS {mcs:2d}: FAILED (lower edge)", flush=True)
        return False

    # Phase 3: sweep the waterfall region with margin
    sweep_lo = int(upper - 2)
    sweep_hi = int(lower + 2)
    print(f"MCS {mcs:2d}: waterfall at [{upper:+.1f}, {lower:+.1f}] dB, "
          f"sweeping [{sweep_lo:+d}, {sweep_hi:+d}]", flush=True)

    results = run_dlsim_sweep(dlsim_cmd, mcs, sweep_lo, sweep_hi,
                              sweep_trials, num_rbs, numerology,
                              ldpc_iter, num_layers, mcs_table)
    if not results:
        print(f"MCS {mcs:2d}: FAILED (sweep)", flush=True)
        return False

    # Write CSV
    csv_path = os.path.join(output_dir, f"table{mcs_table}_mcs{mcs}.csv")
    with open(csv_path, "w") as f:
        f.write("SNR;BLER\n")
        for s, b in results:
            f.write(f"{s:.1f};{b:.6e}\n")

    snr_10 = next((f"{s:+.1f}" for s, b in results if b <= 0.1), "n/a")
    print(f"MCS {mcs:2d}: done — {len(results)} points, "
          f"BLER≤10% at {snr_10} dB → {csv_path}", flush=True)
    return True


def main():
    parser = argparse.ArgumentParser(
        description="Generate BLER vs SNR curves using nr_dlsim")
    parser.add_argument("--dlsim-cmd", default=str(DEFAULT_DLSIM))
    parser.add_argument("--output-dir", default=str(DEFAULT_OUTPUT_DIR))
    parser.add_argument("--ldpc-iter", type=int, default=10)
    parser.add_argument("--num-rbs", type=int, default=106)
    parser.add_argument("--numerology", type=int, default=1)
    parser.add_argument("--num-layers", type=int, default=1)
    parser.add_argument("--probe-trials", type=int, default=200,
                        help="Trials for binary search probes (default: 200)")
    parser.add_argument("--sweep-trials", type=int, default=3000,
                        help="Trials for sweep points (default: 3000)")
    parser.add_argument("--mcs-table", type=int, default=1,
                        help="MCS table index (TS 38.214, default: 1)")
    parser.add_argument("--mcs-start", type=int, default=0)
    parser.add_argument("--mcs-stop", type=int, default=28)
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)

    n_mcs = args.mcs_stop - args.mcs_start + 1
    print(f"=== BLER curve generation ===")
    print(f"  dlsim:      {args.dlsim_cmd}")
    print(f"  MCS table:  {args.mcs_table}")
    print(f"  MCS:        {args.mcs_start}–{args.mcs_stop} ({n_mcs} curves)")
    print(f"  Config:     {args.num_rbs} RBs, numerology {args.numerology}, "
          f"{args.num_layers} layer(s), {args.ldpc_iter} LDPC iter")
    print(f"  Probe:      {args.probe_trials} trials  |  "
          f"Sweep: {args.sweep_trials} trials, 0.2 dB step")
    print(f"  Output:     {args.output_dir}/", flush=True)

    done = 0
    failed = []
    for mcs in range(args.mcs_start, args.mcs_stop + 1):
        ok = generate_mcs_curve(args.dlsim_cmd, mcs, args.mcs_table,
                                args.probe_trials, args.sweep_trials,
                                args.num_rbs, args.numerology,
                                args.ldpc_iter, args.num_layers,
                                args.output_dir)
        if ok:
            done += 1
        else:
            failed.append(mcs)
        print(f"--- [{done + len(failed)}/{n_mcs}] "
              f"{done} ok, {len(failed)} failed ---", flush=True)

    print(f"\n=== Complete: {done}/{n_mcs} curves ===")
    if failed:
        print(f"  Failed: {failed}")

    # Generate verification plot
    plot_path = os.path.join(args.output_dir,
                             f"bler_curves_table{args.mcs_table}.png")
    plot_bler_curves(args.output_dir, plot_path,
                     args.mcs_table, args.mcs_start, args.mcs_stop)

    sys.exit(1 if failed else 0)


def plot_bler_curves(output_dir, plot_path, mcs_table, mcs_start, mcs_stop):
    """Load all CSVs and plot raw data + interpolated curves."""
    try:
        import numpy as np
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import cm
    except ImportError:
        print("  (matplotlib/numpy not available — skipping plot)",
              flush=True)
        return

    fig, (ax_lin, ax_log) = plt.subplots(1, 2, figsize=(16, 7))
    fig.suptitle(f"BLER vs SNR — Table {mcs_table}, MCS {mcs_start}–{mcs_stop}  "
                 f"(data + linear interpolation)", fontsize=13)

    cmap = cm.viridis
    mcs_list = list(range(mcs_start, mcs_stop + 1))
    n_mcs = len(mcs_list)
    snr_fine = np.linspace(-12, 32, 2000)

    for idx, mcs in enumerate(mcs_list):
        csv_path = os.path.join(output_dir, f"table{mcs_table}_mcs{mcs}.csv")
        if not os.path.exists(csv_path):
            continue

        # Load CSV (semicolon-separated, skip header)
        with open(csv_path) as f:
            lines = f.readlines()[1:]
        if not lines:
            continue
        snr_data = []
        bler_data = []
        for line in lines:
            parts = line.strip().split(";")
            if len(parts) == 2:
                snr_data.append(float(parts[0]))
                bler_data.append(float(parts[1]))

        snr_arr = np.array(snr_data)
        bler_arr = np.array(bler_data)
        color = cmap(idx / max(1, n_mcs - 1))

        # Interpolated curve (clamp outside data range)
        bler_interp = np.interp(snr_fine, snr_arr, bler_arr,
                                left=1.0, right=0.0)

        # Linear scale plot
        ax_lin.plot(snr_fine, bler_interp, color=color, linewidth=1,
                    alpha=0.7)
        ax_lin.scatter(snr_arr, bler_arr, color=color, s=12, zorder=5,
                       label=f"MCS {mcs}")

        # Log scale plot (skip zeros)
        mask = bler_interp > 0
        ax_log.plot(snr_fine[mask], bler_interp[mask], color=color,
                    linewidth=1, alpha=0.7)
        mask_data = bler_arr > 0
        ax_log.scatter(snr_arr[mask_data], bler_arr[mask_data],
                       color=color, s=12, zorder=5)

    # Format linear axis
    ax_lin.set_xlabel("SNR (dB)")
    ax_lin.set_ylabel("BLER")
    ax_lin.set_ylim(-0.02, 1.02)
    ax_lin.set_xlim(-10, 30)
    ax_lin.grid(True, alpha=0.3)
    ax_lin.set_title("Linear scale")
    ax_lin.axhline(y=0.1, color='red', linestyle='--', alpha=0.4,
                   label='10% BLER')

    # Format log axis
    ax_log.set_xlabel("SNR (dB)")
    ax_log.set_ylabel("BLER")
    ax_log.set_yscale("log")
    ax_log.set_ylim(1e-4, 1.0)
    ax_log.set_xlim(-10, 30)
    ax_log.grid(True, alpha=0.3, which='both')
    ax_log.set_title("Log scale")
    ax_log.axhline(y=0.1, color='red', linestyle='--', alpha=0.4)

    # Legend (compact)
    ax_lin.legend(fontsize=6, ncol=3, loc='upper right',
                  handletextpad=0.3, columnspacing=0.5)

    fig.tight_layout()
    fig.savefig(plot_path, dpi=150)
    print(f"  Plot saved: {plot_path}", flush=True)


if __name__ == "__main__":
    main()
