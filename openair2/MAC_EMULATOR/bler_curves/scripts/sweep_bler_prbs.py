#!/usr/bin/env python3
"""Sweep BLER curves across PRB counts and MCS values.

Generates BLER waterfall data for each (MCS, nPRB) combination using
nr_dlsim.  Runs multiple dlsim instances in parallel (one per core).

Output directory structure:
    bler_curves_prb_sweep/
        rb{N}/
            table0_mcs{M}.csv   — SNR;BLER data

Usage:
    # Run all MCS, all PRBs, 3 parallel workers:
    python3 sweep_bler_prbs.py --mcs $(seq 0 28) --workers 3

    # Then fit:
    for d in bler_curves_prb_sweep/rb*/; do
        python3 fit_bler_curves.py --input-dir "$d" --mcs-table 0
    done
"""

import argparse
import subprocess
import re
import os
import sys
import time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor, as_completed
import threading

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
DEFAULT_DLSIM = REPO_ROOT / "cmake_targets/ran_build/build/nr_dlsim"
DEFAULT_DIR = SCRIPT_DIR.parent / "dl"
DEFAULT_PARAMS = DEFAULT_DIR / "rb106/table0_params.csv"

PRB_COUNTS = [5, 7, 10, 13, 17, 20, 23, 28, 33, 40, 50, 70, 100, 106]

# macemu uses 106 PRBs (40 MHz, numerology 1) — all simulations use this
# carrier bandwidth, with -b controlling the PDSCH allocation size.
CARRIER_BW = 106

# Thread-safe print and per-worker CPU pinning
_print_lock = threading.Lock()
_core_pool = None  # Assigned in main()
_core_lock = threading.Lock()
_thread_core = threading.local()


def tprint(msg):
    with _print_lock:
        print(msg, flush=True)


def _get_my_core():
    """Get the CPU core assigned to the current thread (sticky)."""
    core = getattr(_thread_core, 'core', None)
    if core is None:
        with _core_lock:
            _thread_core.core = _core_pool.pop(0)
            _core_pool.append(_thread_core.core)  # recycle to back
        core = _thread_core.core
    return core


def run_point(dlsim_cmd, mcs, mcs_table, snr, n_trials, num_rbs,
              numerology, ldpc_iter, num_layers):
    """Run dlsim at a single SNR point, return BLER or None."""
    dlsim_args = [
        dlsim_cmd,
        "-e", str(mcs),
        "-q", str(mcs_table),
        "-s", f"{snr:.2f}",
        "-S", f"{snr + 0.19:.2f}",
        "-n", str(n_trials),
        "-R", str(CARRIER_BW),
        "-b", str(num_rbs),
        "-m", str(numerology),
        "-I", str(ldpc_iter),
        "-x", str(num_layers),
        "-t", "100",
    ]
    # Pin each dlsim to a specific isolated core
    core = _get_my_core()
    cmd = ["taskset", "-c", str(core)] + dlsim_args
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


def load_params_106(params_path):
    """Load all 106-PRB Richards params. Returns dict mcs -> b."""
    hints = {}
    if not os.path.exists(params_path):
        return hints
    with open(params_path) as f:
        for line in f.readlines()[1:]:
            parts = line.strip().split(";")
            if len(parts) >= 3:
                hints[int(parts[0])] = float(parts[2])
    return hints


def find_waterfall(dlsim_cmd, mcs, mcs_table, num_rbs, numerology,
                   ldpc_iter, num_layers, b_hint):
    """Binary search for the waterfall midpoint (BLER ~50%)."""
    lo, hi = b_hint - 5.0, b_hint + 5.0
    best_snr, best_dist = b_hint, 1.0

    for snr in [b_hint, b_hint - 2, b_hint + 2, b_hint - 4, b_hint + 4]:
        bler = run_point(dlsim_cmd, mcs, mcs_table, snr, 3000, num_rbs,
                         numerology, ldpc_iter, num_layers)
        if bler is not None:
            dist = abs(bler - 0.5)
            if dist < best_dist:
                best_snr, best_dist = snr, dist
            if bler > 0.9:
                lo = max(lo, snr)
            elif bler < 0.1:
                hi = min(hi, snr)

    for _ in range(8):
        mid = (lo + hi) / 2.0
        bler = run_point(dlsim_cmd, mcs, mcs_table, mid, 3000, num_rbs,
                         numerology, ldpc_iter, num_layers)
        if bler is None:
            break
        if bler > 0.5:
            lo = mid
        else:
            hi = mid
        dist = abs(bler - 0.5)
        if dist < best_dist:
            best_snr, best_dist = mid, dist

    return best_snr


def resample_one(dlsim_cmd, mcs, mcs_table, b_hint, output_dir,
                 num_rbs, numerology, ldpc_iter, num_layers):
    """Adaptively resample one MCS curve at a given PRB count."""
    tag = f"MCS {mcs:2d} rb{num_rbs:3d}"
    snr = b_hint - 2.0
    snr_max = b_hint + 5.0

    results = []
    zero_count = 0
    prev_bler = 1.0

    while snr <= snr_max and zero_count < 3:
        if prev_bler < 1e-3:
            break

        trials = 3000 if prev_bler > 0.1 else 10000

        bler = run_point(dlsim_cmd, mcs, mcs_table, snr, trials,
                         num_rbs, numerology, ldpc_iter, num_layers)

        if bler is None:
            snr += 0.1
            continue

        results.append((snr, bler))

        if bler == 0:
            zero_count += 1
        else:
            zero_count = 0

        if bler >= 0.9:
            step = 0.20
        elif bler >= 0.001:
            step = 0.05
        else:
            step = 0.20

        prev_bler = bler if bler > 0 else prev_bler
        snr += step

    os.makedirs(output_dir, exist_ok=True)
    csv_path = os.path.join(output_dir, f"table{mcs_table}_mcs{mcs}.csv")
    results.sort()
    with open(csv_path, "w") as f:
        f.write("SNR;BLER\n")
        for s, b in results:
            f.write(f"{s:.2f};{b:.6e}\n")

    n_waterfall = sum(1 for _, b in results if 0 < b < 1)
    snr_10 = next((f"{s:+.1f}" for s, b in results if b <= 0.1), "n/a")
    tprint(f"  [{tag}] {len(results)} pts, {n_waterfall} waterfall, "
           f"BLER<=10% at {snr_10} dB")
    return len(results) > 0


def process_combo(args_tuple):
    """Process one (MCS, nPRB) combination. Called from thread pool."""
    (dlsim_cmd, mcs, mcs_table, num_rbs, numerology, ldpc_iter,
     num_layers, b_hint_106, output_base) = args_tuple

    rb_dir = os.path.join(output_base, f"rb{num_rbs}")
    csv_path = os.path.join(rb_dir, f"table{mcs_table}_mcs{mcs}.csv")

    if os.path.exists(csv_path):
        return (mcs, num_rbs, "skip")

    tag = f"MCS {mcs:2d} rb{num_rbs:3d}"
    tprint(f"  [{tag}] start — finding waterfall (hint {b_hint_106:+.1f} dB)")

    b_found = find_waterfall(dlsim_cmd, mcs, mcs_table, num_rbs,
                              numerology, ldpc_iter, num_layers, b_hint_106)
    shift = b_found - b_hint_106
    tprint(f"  [{tag}] waterfall at {b_found:+.1f} dB (shift {shift:+.1f} dB)")

    ok = resample_one(dlsim_cmd, mcs, mcs_table, b_found, rb_dir,
                       num_rbs, numerology, ldpc_iter, num_layers)
    return (mcs, num_rbs, "ok" if ok else "fail")


def main():
    parser = argparse.ArgumentParser(
        description="Sweep BLER curves across PRB counts (parallel)")
    parser.add_argument("--dlsim-cmd", default=str(DEFAULT_DLSIM))
    parser.add_argument("--dir", default=str(DEFAULT_DIR))
    parser.add_argument("--params-106", default=str(DEFAULT_PARAMS))
    parser.add_argument("--mcs-table", type=int, default=0)
    parser.add_argument("--mcs", type=int, nargs="+", required=True)
    parser.add_argument("--prbs", type=int, nargs="+", default=PRB_COUNTS)
    parser.add_argument("--numerology", type=int, default=1)
    parser.add_argument("--ldpc-iter", type=int, default=10)
    parser.add_argument("--num-layers", type=int, default=1)
    parser.add_argument("--workers", type=int, default=3,
                        help="Number of parallel dlsim workers (default: 3)")
    args = parser.parse_args()

    hints_106 = load_params_106(args.params_106)

    # Set up per-worker CPU pinning: cores 0-19, one per worker
    global _core_pool
    _core_pool = list(range(args.workers))  # cores 0..N-1, each worker gets one

    # Build work list: highest MCS first
    work = []
    for mcs in sorted(args.mcs, reverse=True):
        b_hint = hints_106.get(mcs, 0.0)
        for num_rbs in args.prbs:
            work.append((
                args.dlsim_cmd, mcs, args.mcs_table, num_rbs,
                args.numerology, args.ldpc_iter, args.num_layers,
                b_hint, args.dir
            ))

    total = len(work)
    print(f"=== BLER PRB sweep (parallel) ===")
    print(f"  MCS:     {sorted(args.mcs)}")
    print(f"  PRBs:    {args.prbs}")
    print(f"  Total:   {total} (MCS, PRB) combinations")
    print(f"  Workers: {args.workers}")
    print(f"  Config:  mu={args.numerology}, {args.ldpc_iter} LDPC iter, "
          f"carrier {CARRIER_BW} PRBs")
    print(f"  Output:  {args.dir}/")
    print(flush=True)

    t_start = time.time()
    done = 0
    failed = []
    skipped = 0

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(process_combo, w): w for w in work}

        for future in as_completed(futures):
            mcs, num_rbs, status = future.result()
            done += 1
            if status == "skip":
                skipped += 1
            elif status == "fail":
                failed.append((mcs, num_rbs))

            elapsed = time.time() - t_start
            active = done - skipped
            if active > 0:
                rate = elapsed / active
                remaining = sum(1 for f in futures if not futures[f] == "skip"
                                and not f.done())
                # Simple estimate
                eta = rate * (total - done) / max(args.workers, 1)
            else:
                eta = 0
            if done % 5 == 0 or status == "fail":
                tprint(f"  --- progress: {done}/{total} done, "
                       f"{skipped} skipped, {len(failed)} failed, "
                       f"{elapsed/60:.0f}m elapsed, ~{eta/60:.0f}m remaining ---")

    elapsed = time.time() - t_start
    print(f"\n{'='*60}")
    print(f"=== Sweep complete: {done - skipped - len(failed)} new + "
          f"{skipped} skipped + {len(failed)} failed = {total} total "
          f"in {elapsed/60:.1f} min ===")
    if failed:
        print(f"  Failed: {failed}")

    print(f"\nNext: fit each PRB count:")
    print(f"  for d in {args.dir}/rb*/; do")
    print(f"    python3 openair2/MAC_EMULATOR/bler_curves/scripts/fit_bler_curves.py --input-dir \"$d\" "
          f"--mcs-table {args.mcs_table}")
    print(f"  done")

    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
