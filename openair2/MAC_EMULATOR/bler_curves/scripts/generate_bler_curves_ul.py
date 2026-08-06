#!/usr/bin/env python3
"""Generate UL (PUSCH) BLER vs SNR lookup tables using nr_ulsim.

Mirror of generate_bler_curves.py for the UL path.  Same waterfall-edge
binary search + 0.2 dB sweep + Richards-friendly CSV output, just driven
by nr_ulsim (the PUSCH link-level simulator) instead of nr_dlsim.

The output CSVs use the same naming scheme so macemu can load them into
a separate per-direction Richards table without further format work.

PUSCH waveform: this script generates **CP-OFDM** curves only.  DFT-s-OFDM
(transform-precoded PUSCH) has materially different BLER vs SNR and is
not modelled here — macemu should AssertFatal if a UE actually runs
with transform precoding enabled until UL DFT-s-OFDM curves exist.

Usage:
    python3 generate_bler_curves_ul.py --ulsim-cmd ./cmake_targets/ran_build/build/nr_ulsim
    python3 generate_bler_curves_ul.py --ulsim-cmd ./cmake_targets/ran_build/build/nr_ulsim --mcs-table 1
    python3 generate_bler_curves_ul.py --ulsim-cmd ./cmake_targets/ran_build/build/nr_ulsim --mcs-start 9 --mcs-stop 9

CLI-flag mapping changes vs nr_dlsim (kept in one place to ease syncing
this script with future updates to generate_bler_curves.py):
    MCS         dlsim: -e   ulsim: -m
    numerology  dlsim: -m   ulsim: -u
    num layers  dlsim: -x   ulsim: -W
    everything else (-q, -s, -S, -n, -R, -I, -t) is identical.
"""

import argparse
import subprocess
import re
import os
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
DEFAULT_ULSIM = REPO_ROOT / "cmake_targets/ran_build/build/nr_ulsim"
DEFAULT_OUTPUT_DIR = SCRIPT_DIR.parent / "ul"

# Carrier bandwidth (must be one of OAI's allowed N_RB values for the given
# numerology — see get_samplerate_and_bw in common/utils/nr/nr_common.c).  We
# keep the carrier fixed at 106 (40 MHz @ 30 kHz SCS) and vary the PUSCH
# allocation via -r, exactly like sweep_bler_prbs.py does on the DL side.
DEFAULT_CARRIER_RBS = 106


def ulsim_cmd_for(ulsim_cmd, mcs, snr_lo, snr_hi, n_trials, num_rbs,
                  numerology, ldpc_iter, num_layers, mcs_table,
                  carrier_rbs):
    """Build the nr_ulsim CLI for a single SNR (or short sweep) point.

    NOTE: we DO NOT pass -Z, so transform_precoding stays disabled
    (CP-OFDM).  See module docstring."""
    return [
        ulsim_cmd,
        "-m", str(mcs),                  # ulsim: MCS (dlsim uses -e)
        "-q", str(mcs_table),
        "-s", f"{snr_lo:.2f}",
        "-S", f"{snr_hi:.2f}",
        "-n", str(n_trials),
        "-R", str(carrier_rbs),          # carrier N_RB (must be a valid OAI BW)
        "-r", str(num_rbs),              # PUSCH allocation size
        "-u", str(numerology),           # ulsim: numerology (dlsim uses -m)
        "-I", str(ldpc_iter),
        "-W", str(num_layers),           # ulsim: layers (dlsim uses -x)
        "-t", "100",                     # disable early stop (70% throughput cutoff)
    ]


def run_ulsim_point(ulsim_cmd, mcs, snr, n_trials, num_rbs, numerology,
                    ldpc_iter, num_layers, mcs_table, carrier_rbs):
    """Run nr_ulsim at a single SNR point, return BLER."""
    cmd = ulsim_cmd_for(ulsim_cmd, mcs, snr, snr + 0.19, n_trials,
                        num_rbs, numerology, ldpc_iter, num_layers, mcs_table,
                        carrier_rbs)
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    except subprocess.TimeoutExpired:
        print(f"    TIMEOUT at SNR {snr:.1f}", flush=True)
        return None
    except Exception as e:
        print(f"    ERROR at SNR {snr:.1f}: {e}", flush=True)
        return None

    # ulsim may exit non-zero at very low SNR (MAC errors) but still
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


def binary_search_edge(ulsim_cmd, mcs, target_bler, n_trials, num_rbs,
                       numerology, ldpc_iter, num_layers, mcs_table,
                       carrier_rbs,
                       snr_low, snr_high, label):
    """Binary search to find SNR where BLER crosses target_bler.
    Returns SNR value, or None on failure."""
    print(f"  finding {label} (BLER≈{target_bler}) in "
          f"[{snr_low:+.1f}, {snr_high:+.1f}]", flush=True)

    for i in range(15):
        if snr_high - snr_low < 0.3:
            break
        snr_mid = (snr_low + snr_high) / 2.0
        bler = run_ulsim_point(ulsim_cmd, mcs, snr_mid, n_trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               mcs_table, carrier_rbs)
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


def run_ulsim_sweep(ulsim_cmd, mcs, snr_lo, snr_hi, n_trials, num_rbs,
                    numerology, ldpc_iter, num_layers, mcs_table,
                    carrier_rbs):
    """Run ulsim's built-in sweep, return list of (snr, bler) tuples."""
    cmd = ulsim_cmd_for(ulsim_cmd, mcs, snr_lo, snr_hi, n_trials,
                        num_rbs, numerology, ldpc_iter, num_layers, mcs_table,
                        carrier_rbs)
    n_points = int((snr_hi - snr_lo) / 0.2) + 1
    print(f"  sweeping {snr_lo:+.1f} to {snr_hi:+.1f} dB "
          f"({n_points} pts × {n_trials} trials)", flush=True)

    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True)
    except Exception as e:
        print(f"  failed to start ulsim: {e}", flush=True)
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
        print(f"  (ulsim exited {proc.returncode} — "
              f"normal at low SNR)", flush=True)
    return results


def generate_mcs_curve(ulsim_cmd, mcs, mcs_table, probe_trials, sweep_trials,
                       num_rbs, numerology, ldpc_iter, num_layers, output_dir,
                       carrier_rbs):
    """Generate BLER curve for one MCS."""
    print(f"\nMCS {mcs:2d} (table {mcs_table}, UL CP-OFDM, "
          f"{num_rbs}/{carrier_rbs} RBs): locating waterfall", flush=True)

    # Phase 1: binary search for upper edge (BLER drops below 0.99)
    upper = binary_search_edge(ulsim_cmd, mcs, 0.99, probe_trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               mcs_table, carrier_rbs,
                               snr_low=-10.0, snr_high=30.0,
                               label="upper edge")
    if upper is None:
        print(f"MCS {mcs:2d}: FAILED (upper edge)", flush=True)
        return False

    # Phase 2: binary search for lower edge (BLER drops below 0.01)
    lower = binary_search_edge(ulsim_cmd, mcs, 0.01, probe_trials,
                               num_rbs, numerology, ldpc_iter, num_layers,
                               mcs_table, carrier_rbs,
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

    results = run_ulsim_sweep(ulsim_cmd, mcs, sweep_lo, sweep_hi,
                              sweep_trials, num_rbs, numerology,
                              ldpc_iter, num_layers, mcs_table, carrier_rbs)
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
        description="Generate UL PUSCH BLER vs SNR curves using nr_ulsim (CP-OFDM only)")
    parser.add_argument("--ulsim-cmd", default=str(DEFAULT_ULSIM))
    parser.add_argument("--output-dir", default=str(DEFAULT_OUTPUT_DIR))
    parser.add_argument("--ldpc-iter", type=int, default=10)
    parser.add_argument("--num-rbs", type=int, default=106,
                        help="PUSCH allocation size in RBs")
    parser.add_argument("--carrier-rbs", type=int, default=DEFAULT_CARRIER_RBS,
                        help=f"Carrier N_RB (must be a valid OAI BW for the chosen numerology; "
                             f"default {DEFAULT_CARRIER_RBS})")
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
    print(f"=== UL BLER curve generation (CP-OFDM) ===")
    print(f"  ulsim:      {args.ulsim_cmd}")
    print(f"  MCS table:  {args.mcs_table}")
    print(f"  MCS:        {args.mcs_start}–{args.mcs_stop} ({n_mcs} curves)")
    print(f"  Config:     {args.num_rbs}/{args.carrier_rbs} RBs (PUSCH/carrier), "
          f"numerology {args.numerology}, "
          f"{args.num_layers} layer(s), {args.ldpc_iter} LDPC iter")
    print(f"  Probe:      {args.probe_trials} trials  |  "
          f"Sweep: {args.sweep_trials} trials, 0.2 dB step")
    print(f"  Output:     {args.output_dir}/", flush=True)

    done = 0
    failed = []
    for mcs in range(args.mcs_start, args.mcs_stop + 1):
        ok = generate_mcs_curve(args.ulsim_cmd, mcs, args.mcs_table,
                                args.probe_trials, args.sweep_trials,
                                args.num_rbs, args.numerology,
                                args.ldpc_iter, args.num_layers,
                                args.output_dir, args.carrier_rbs)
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
                             f"bler_curves_ul_table{args.mcs_table}.png")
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
    fig.suptitle(f"UL PUSCH BLER vs SNR (CP-OFDM) — Table {mcs_table}, MCS {mcs_start}–{mcs_stop}  "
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

        bler_interp = np.interp(snr_fine, snr_arr, bler_arr,
                                left=1.0, right=0.0)

        ax_lin.plot(snr_fine, bler_interp, color=color, linewidth=1,
                    alpha=0.7)
        ax_lin.scatter(snr_arr, bler_arr, color=color, s=12, zorder=5,
                       label=f"MCS {mcs}")

        mask = bler_interp > 0
        ax_log.plot(snr_fine[mask], bler_interp[mask], color=color,
                    linewidth=1, alpha=0.7)
        mask_data = bler_arr > 0
        ax_log.scatter(snr_arr[mask_data], bler_arr[mask_data],
                       color=color, s=12, zorder=5)

    ax_lin.set_xlabel("SNR (dB)")
    ax_lin.set_ylabel("BLER")
    ax_lin.set_ylim(-0.02, 1.02)
    ax_lin.set_xlim(-10, 30)
    ax_lin.grid(True, alpha=0.3)
    ax_lin.set_title("Linear scale")
    ax_lin.axhline(y=0.1, color='red', linestyle='--', alpha=0.4,
                   label="BLER=0.1")
    ax_lin.legend(loc='upper right', fontsize=7, ncol=2)

    ax_log.set_xlabel("SNR (dB)")
    ax_log.set_ylabel("BLER (log)")
    ax_log.set_yscale("log")
    ax_log.set_ylim(1e-4, 1.0)
    ax_log.set_xlim(-10, 30)
    ax_log.grid(True, which="both", alpha=0.3)
    ax_log.set_title("Log scale")
    ax_log.axhline(y=0.1, color='red', linestyle='--', alpha=0.4)

    plt.tight_layout()
    plt.savefig(plot_path, dpi=110)
    plt.close(fig)
    print(f"  Plot: {plot_path}", flush=True)


if __name__ == "__main__":
    main()
