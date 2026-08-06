#!/usr/bin/env python3
"""Fit Richards curve (c>=1) to BLER waterfall data.

Loads table{T}_mcs{M}.csv files produced by generate_bler_curves.py,
fits a generalized logistic (Richards curve) in log domain:

    BLER(SNR) = 1 / (1 + exp(a * (SNR - b)))^c

3 parameters per MCS:
    a — steepness of the waterfall
    b — SNR midpoint
    c — asymmetry (c>=1 enforced: elbow at BLER=1 side, clean log tail)

Usage:
    python3 fit_bler_curves.py --input-dir openair2/MAC_EMULATOR/bler_curves/dl --mcs-table 0
"""

import argparse
import os
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import curve_fit


BLER_FLOOR = 1e-4  # ignore data below this (statistical noise)
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_INPUT_DIR = SCRIPT_DIR.parent / "dl"


def richards(snr, a, b, c):
    """Richards curve: BLER = 1 / (1 + exp(a * (SNR - b)))^c"""
    x = a * (snr - b)
    x = np.clip(x, -50, 50)
    return np.power(1.0 + np.exp(x), -c)


def log_richards(snr, a, b, c):
    """Log of Richards curve, for fitting in log domain."""
    return np.log(np.clip(richards(snr, a, b, c), 1e-15, None))


def load_csv(csv_path):
    """Load SNR;BLER CSV, return arrays."""
    snr, bler = [], []
    with open(csv_path) as f:
        for line in f.readlines()[1:]:
            parts = line.strip().split(";")
            if len(parts) == 2:
                snr.append(float(parts[0]))
                bler.append(float(parts[1]))
    return np.array(snr), np.array(bler)


def fit_mcs(snr, bler, mcs):
    """Fit Richards curve to one MCS. Returns (a, b, c, rmse) or None."""
    mask = (bler >= BLER_FLOOR) & (bler < 1.0)
    if mask.sum() < 3:
        print(f"  MCS {mcs:2d}: only {mask.sum()} points in (0,1) — skipping")
        return None

    snr_fit = snr[mask]
    bler_fit = bler[mask]
    log_bler_fit = np.log(bler_fit)

    idx_50 = np.argmin(np.abs(bler_fit - 0.5))
    b0 = snr_fit[idx_50]

    try:
        popt, _ = curve_fit(
            log_richards, snr_fit, log_bler_fit,
            p0=[8.0, b0, 1.0],
            bounds=([0.5, -15, 1.0], [50, 35, 10]),
            maxfev=10000,
        )
    except Exception as e:
        print(f"  MCS {mcs:2d}: fit failed — {e}")
        return None

    a, b, c = popt
    rmse = np.sqrt(np.mean((log_bler_fit - log_richards(snr_fit, a, b, c)) ** 2))

    mask_mid = (bler_fit >= 0.01) & (bler_fit <= 0.5)
    if mask_mid.sum() > 0:
        max_err = np.max(np.abs(bler_fit[mask_mid] - richards(snr_fit[mask_mid], a, b, c)))
    else:
        max_err = float('nan')

    quality = "OK" if rmse < 0.5 else "POOR"
    print(f"  MCS {mcs:2d}: a={a:6.2f}  b={b:+6.2f} dB  c={c:.3f}  "
          f"log-RMSE={rmse:.3f}  max|err|={max_err:.4f}  [{quality}]")

    return a, b, c, rmse


def main():
    parser = argparse.ArgumentParser(
        description="Fit Richards curve to BLER waterfall data")
    parser.add_argument("--input-dir", default=str(DEFAULT_INPUT_DIR))
    parser.add_argument("--mcs-table", type=int, default=0)
    parser.add_argument("--mcs-start", type=int, default=0)
    parser.add_argument("--mcs-stop", type=int, default=28)
    args = parser.parse_args()

    print(f"=== Richards curve fitting (table {args.mcs_table}, "
          f"MCS {args.mcs_start}–{args.mcs_stop}) ===")
    print(f"  Model: BLER(SNR) = 1 / (1 + exp(a*(SNR-b)))^c  [c>=1]\n")

    results = {}
    poor = []

    for mcs in range(args.mcs_start, args.mcs_stop + 1):
        csv_path = os.path.join(args.input_dir,
                                f"table{args.mcs_table}_mcs{mcs}.csv")
        if not os.path.exists(csv_path):
            print(f"  MCS {mcs:2d}: no CSV found")
            continue

        snr, bler = load_csv(csv_path)
        fit = fit_mcs(snr, bler, mcs)
        if fit is not None:
            results[mcs] = fit
            if fit[3] >= 0.5:
                poor.append(mcs)

    # Write parameters CSV
    params_path = os.path.join(args.input_dir,
                               f"table{args.mcs_table}_params.csv")
    with open(params_path, "w") as f:
        f.write("mcs;a;b;c;log_rmse\n")
        for mcs in sorted(results):
            a, b, c, rmse = results[mcs]
            f.write(f"{mcs};{a:.6f};{b:.6f};{c:.6f};{rmse:.6f}\n")
    print(f"\nParameters: {params_path} ({len(results)} curves)")

    if poor:
        print(f"Poor fits (log-RMSE >= 0.5): MCS {poor}")
    else:
        print("All fits OK (log-RMSE < 0.5)")

    # Generate verification plot
    plot_path = os.path.join(args.input_dir,
                             f"bler_fit_table{args.mcs_table}.png")
    plot_fits(args.input_dir, args.mcs_table, results,
              args.mcs_start, args.mcs_stop, plot_path)

    sys.exit(1 if poor else 0)


def plot_fits(input_dir, mcs_table, results, mcs_start, mcs_stop, plot_path):
    """Plot data + fitted Richards curves (linear and log scale)."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import cm
    except ImportError:
        print("  (matplotlib not available — skipping plot)")
        return

    fig, (ax_lin, ax_log) = plt.subplots(1, 2, figsize=(16, 7))
    fig.suptitle(f"BLER Richards Fit (c>=1) — Table {mcs_table}, "
                 f"MCS {mcs_start}–{mcs_stop}  |  "
                 r"$\mathrm{BLER} = (1 + e^{a(SNR-b)})^{-c}$",
                 fontsize=13)

    cmap = cm.viridis
    mcs_list = list(range(mcs_start, mcs_stop + 1))
    n_mcs = len(mcs_list)
    snr_fine = np.linspace(-12, 32, 2000)

    for idx, mcs in enumerate(mcs_list):
        csv_path = os.path.join(input_dir,
                                f"table{mcs_table}_mcs{mcs}.csv")
        if not os.path.exists(csv_path) or mcs not in results:
            continue

        snr, bler = load_csv(csv_path)
        a, b, c, rmse = results[mcs]
        color = cmap(idx / max(1, n_mcs - 1))

        bler_fit = richards(snr_fine, a, b, c)

        ax_lin.plot(snr_fine, bler_fit, color=color, linewidth=1, alpha=0.7)
        ax_lin.scatter(snr, bler, color=color, s=12, zorder=5,
                       label=f"MCS {mcs}")

        mask = bler_fit > 1e-6
        ax_log.plot(snr_fine[mask], bler_fit[mask], color=color,
                    linewidth=1, alpha=0.7)
        mask_d = bler > 0
        ax_log.scatter(snr[mask_d], bler[mask_d], color=color,
                       s=12, zorder=5)

    ax_lin.set_xlabel("SNR (dB)")
    ax_lin.set_ylabel("BLER")
    ax_lin.set_ylim(-0.02, 1.02)
    ax_lin.set_xlim(-10, 30)
    ax_lin.grid(True, alpha=0.3)
    ax_lin.set_title("Linear scale — data (dots) + fit (lines)")
    ax_lin.axhline(y=0.1, color='red', linestyle='--', alpha=0.4,
                   label='10% BLER')
    ax_lin.legend(fontsize=6, ncol=3, loc='upper right',
                  handletextpad=0.3, columnspacing=0.5)

    ax_log.set_xlabel("SNR (dB)")
    ax_log.set_ylabel("BLER")
    ax_log.set_yscale("log")
    ax_log.set_ylim(1e-6, 1.0)
    ax_log.set_xlim(-10, 30)
    ax_log.grid(True, alpha=0.3, which='both')
    ax_log.set_title("Log scale — data (dots) + fit (lines)")
    ax_log.axhline(y=0.1, color='red', linestyle='--', alpha=0.4)

    fig.tight_layout()
    fig.savefig(plot_path, dpi=150)
    print(f"  Plot saved: {plot_path}")


if __name__ == "__main__":
    main()
