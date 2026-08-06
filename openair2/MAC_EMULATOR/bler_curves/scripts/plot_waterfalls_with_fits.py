#!/usr/bin/env python3
"""Per-direction overview plot: one subplot per MCS, BLER vs SNR with raw
data points + fitted Richards lines, color-coded by PRB count.

Reads:
  - <sweep_dir>/rb{N}/table0_mcs{M}.csv          (raw points)
  - <sweep_dir>/rb{N}/table0_params.csv          (fit params a, b, c, log_rmse)

Outputs one self-contained PNG covering MCS 0..28 across all PRBs.

Usage:
    python3 openair2/MAC_EMULATOR/bler_curves/scripts/plot_waterfalls_with_fits.py \\
        --dir openair2/MAC_EMULATOR/bler_curves/ul \\
        --output waterfalls_with_fits_ul.png --title "UL PUSCH CP-OFDM"
    python3 openair2/MAC_EMULATOR/bler_curves/scripts/plot_waterfalls_with_fits.py \\
        --dir openair2/MAC_EMULATOR/bler_curves/dl \\
        --output waterfalls_with_fits_dl.png --title "DL PDSCH"
"""

import argparse
import os
import csv as _csv
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.cm as cm


def load_csv(path):
    snr, bler = [], []
    with open(path) as f:
        for line in f.readlines()[1:]:
            parts = line.strip().split(";")
            if len(parts) == 2:
                try:
                    snr.append(float(parts[0]))
                    bler.append(float(parts[1]))
                except ValueError:
                    continue
    return np.array(snr), np.array(bler)


def load_params(path):
    """Return {mcs: (a, b, c, rmse)} from a params CSV."""
    if not os.path.exists(path):
        return {}
    out = {}
    with open(path) as f:
        for row in _csv.DictReader(f, delimiter=";"):
            try:
                mcs = int(row["mcs"])
                a = float(row["a"])
                b = float(row["b"])
                c = float(row["c"])
                rmse = float(row["log_rmse"])
                out[mcs] = (a, b, c, rmse)
            except (ValueError, KeyError):
                continue
    return out


def richards(snr, a, b, c):
    x = np.clip(a * (snr - b), -50, 50)
    return np.power(1.0 + np.exp(x), -c)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dir", required=True,
                   help="Sweep dir (contains rb*/table0_mcs*.csv and table0_params.csv)")
    p.add_argument("--output", required=True)
    p.add_argument("--title", default="BLER Waterfalls")
    p.add_argument("--mcs-table", type=int, default=0)
    p.add_argument("--mcs", type=int, nargs="+", default=list(range(0, 29)))
    p.add_argument("--prb-min", type=int, default=1)
    p.add_argument("--prb-max", type=int, default=106)
    args = p.parse_args()

    mcs_list = sorted(args.mcs)
    n_mcs = len(mcs_list)
    prbs = list(range(args.prb_min, args.prb_max + 1))
    colors = cm.viridis(np.linspace(0, 1, len(prbs)))

    ncols = 4
    nrows = (n_mcs + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=(5.5 * ncols, 4 * nrows),
                             squeeze=False)

    snr_fine = np.linspace(-12, 32, 2000)

    for idx, mcs in enumerate(mcs_list):
        ax = axes[idx // ncols][idx % ncols]

        poor_count = 0
        ok_count = 0
        snr_min_seen = float("inf")
        snr_max_seen = float("-inf")

        for pi, prb in enumerate(prbs):
            rb_dir = os.path.join(args.dir, f"rb{prb}")
            csv_path = os.path.join(rb_dir, f"table{args.mcs_table}_mcs{mcs}.csv")
            params_path = os.path.join(rb_dir, f"table{args.mcs_table}_params.csv")
            if not os.path.exists(csv_path):
                continue

            snr, bler = load_csv(csv_path)
            if len(snr) == 0:
                continue
            bler_plot = np.where(bler > 0, bler, 1e-5)
            ax.scatter(snr, bler_plot, color=colors[pi], s=4,
                       alpha=0.6, zorder=2)
            snr_min_seen = min(snr_min_seen, float(snr.min()))
            snr_max_seen = max(snr_max_seen, float(snr.max()))

            params = load_params(params_path)
            if mcs in params:
                a, b, c, rmse = params[mcs]
                fit_curve = richards(snr_fine, a, b, c)
                # Show fit only across data range to avoid extrapolation
                mask = (snr_fine >= snr.min() - 0.5) & \
                       (snr_fine <= snr.max() + 0.5)
                ax.plot(snr_fine[mask], fit_curve[mask],
                        color=colors[pi], linewidth=0.8, alpha=0.7, zorder=3)
                if rmse >= 0.5:
                    poor_count += 1
                else:
                    ok_count += 1

        ax.set_title(f"MCS {mcs}  ({ok_count} ok / {poor_count} poor)",
                     fontsize=10)
        ax.set_ylim(1e-4, 1.5)
        ax.set_yscale("log")
        # Per-subplot x-axis bound to the actual data range with 1 dB padding.
        # Low-MCS waterfalls sit around -5 dB, high-MCS around +25 dB — sharing
        # a single -10..+30 range squashes every subplot into a sliver.
        if snr_min_seen < snr_max_seen:
            ax.set_xlim(snr_min_seen - 1.0, snr_max_seen + 1.0)
        ax.set_xlabel("SNR (dB)")
        ax.set_ylabel("BLER")
        ax.grid(True, alpha=0.3, which="both")
        ax.axhline(y=0.1, color="red", linestyle="--", alpha=0.4)

    # PRB colorbar
    sm = plt.cm.ScalarMappable(cmap=cm.viridis,
                               norm=plt.Normalize(vmin=prbs[0], vmax=prbs[-1]))
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=axes, location="right",
                        fraction=0.015, pad=0.02)
    cbar.set_label("nPRB")

    # Hide unused subplots
    for idx in range(n_mcs, nrows * ncols):
        axes[idx // ncols][idx % ncols].set_visible(False)

    fig.suptitle(f"{args.title} — data (dots) + Richards fit (lines)"
                 f"\n red dashed: BLER=0.1   |   per-subplot: (ok/poor fits)",
                 fontsize=14, y=0.999)
    plt.savefig(args.output, dpi=130, bbox_inches="tight")
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
