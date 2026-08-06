#!/usr/bin/env python3
"""Parallel UL BLER sweep driver — pins each worker to a specific CPU core
so that isolated CPUs (`isolcpus=...` on the kernel cmdline) are actually
used.

A wide affinity mask alone is NOT enough on a host with isolated cores: the
Linux scheduler will only place tasks on `isolcpus` cores when a task is
*explicitly pinned* there.  This driver runs one worker per requested core
and calls `os.sched_setaffinity(0, {core})` on worker init so every nr_ulsim
spawned from that worker inherits the same single-CPU pinning.

Each worker invokes generate_bler_curves_ul.py for one (PRB, MCS) curve at
a time.  Existing CSVs are skipped (resumable).

Usage:
    python3 sweep_bler_ul_parallel.py [--cores 1-19] [...]
"""

import argparse
import multiprocessing as mp
import os
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]


def worker_init(core_list, slot_q):
    """Each worker pulls a unique slot from the queue and pins to its core."""
    slot = slot_q.get()
    core = core_list[slot]
    os.sched_setaffinity(0, {core})
    print(f"[worker] pid {os.getpid()} pinned to core {core}", flush=True)


def run_curve(job):
    prb = job["prb"]
    mcs = job["mcs"]
    out_dir = Path(job["out_dir"])
    rb_dir = out_dir / f"rb{prb}"
    rb_dir.mkdir(parents=True, exist_ok=True)
    csv = rb_dir / f"table{job['mcs_table']}_mcs{mcs}.csv"
    if csv.exists() and csv.stat().st_size > 0:
        return (prb, mcs, "skip")
    log_path = rb_dir / f"mcs{mcs}.log"
    cmd = [
        sys.executable,
        str(Path(job["oai_dir"]) / "openair2/MAC_EMULATOR/bler_curves/scripts/generate_bler_curves_ul.py"),
        "--ulsim-cmd", job["ulsim"],
        "--output-dir", str(rb_dir),
        "--num-rbs", str(prb),
        "--mcs-start", str(mcs), "--mcs-stop", str(mcs),
        "--mcs-table", str(job["mcs_table"]),
        "--probe-trials", str(job["probe_trials"]),
        "--sweep-trials", str(job["sweep_trials"]),
        "--numerology", str(job["numerology"]),
        "--ldpc-iter", str(job["ldpc_iter"]),
        "--num-layers", str(job["num_layers"]),
    ]
    with open(log_path, "w") as f:
        rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT,
                            cwd=job["oai_dir"]).returncode
    ok = csv.exists() and csv.stat().st_size > 0
    return (prb, mcs, "ok" if ok else f"fail rc={rc}")


def parse_core_spec(s):
    """Parse a list like '1-19' or '4-19,1-3' into a sorted list of int cores."""
    out = []
    for part in s.split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-")
            out.extend(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--oai-dir", default=str(REPO_ROOT),
                    help="repository root (default: inferred from this script)")
    ap.add_argument("--ulsim", default=None,
                    help="default: <oai-dir>/cmake_targets/ran_build/build/nr_ulsim")
    ap.add_argument("--output-dir", default=None,
                    help="default: <oai-dir>/openair2/MAC_EMULATOR/bler_curves/ul")
    ap.add_argument("--cores", default="1-19",
                    help="CPU cores to use; one worker per core "
                         "(default: 1-19 = 19 workers, leaves core 0 for OS)")
    ap.add_argument("--prb-min", type=int, default=1)
    ap.add_argument("--prb-max", type=int, default=106)
    ap.add_argument("--mcs-min", type=int, default=0)
    ap.add_argument("--mcs-max", type=int, default=28)
    ap.add_argument("--mcs-table", type=int, default=0)
    ap.add_argument("--probe-trials", type=int, default=200)
    ap.add_argument("--sweep-trials", type=int, default=3000)
    ap.add_argument("--num-layers", type=int, default=1)
    ap.add_argument("--ldpc-iter", type=int, default=10)
    ap.add_argument("--numerology", type=int, default=1)
    args = ap.parse_args()

    cores = parse_core_spec(args.cores)
    if not cores:
        print("error: no cores parsed from --cores", file=sys.stderr)
        return 2
    ulsim = args.ulsim or f"{args.oai_dir}/cmake_targets/ran_build/build/nr_ulsim"
    out_dir = args.output_dir or f"{args.oai_dir}/openair2/MAC_EMULATOR/bler_curves/ul"
    Path(out_dir).mkdir(parents=True, exist_ok=True)

    # Interleave PRBs (instead of sweeping rb1's 29 MCS first, etc.) so big and
    # small allocations run concurrently — better core utilisation, less of
    # a long tail at the end on rb=106.
    prbs = list(range(args.prb_min, args.prb_max + 1))
    mcss = list(range(args.mcs_min, args.mcs_max + 1))
    jobs = []
    for mcs in mcss:
        for prb in prbs:
            jobs.append({
                "prb": prb, "mcs": mcs,
                "out_dir": out_dir, "ulsim": ulsim,
                "mcs_table": args.mcs_table,
                "probe_trials": args.probe_trials,
                "sweep_trials": args.sweep_trials,
                "num_layers": args.num_layers,
                "ldpc_iter": args.ldpc_iter,
                "numerology": args.numerology,
                "oai_dir": args.oai_dir,
            })

    n_workers = len(cores)
    print(f"=== UL BLER parallel sweep ===")
    print(f"  cores:    {cores}")
    print(f"  workers:  {n_workers}")
    print(f"  PRB:      {args.prb_min}..{args.prb_max}")
    print(f"  MCS:      {args.mcs_min}..{args.mcs_max} (table {args.mcs_table})")
    print(f"  jobs:     {len(jobs)}")
    print(f"  out:      {out_dir}", flush=True)

    ctx = mp.get_context("spawn")
    slot_q = ctx.Queue()
    for i in range(n_workers):
        slot_q.put(i)

    done = skip = fail = 0
    with ctx.Pool(n_workers, initializer=worker_init,
                  initargs=(cores, slot_q)) as pool:
        for prb, mcs, status in pool.imap_unordered(run_curve, jobs):
            if status == "ok":
                done += 1
            elif status == "skip":
                skip += 1
            else:
                fail += 1
            total = done + skip + fail
            print(f"  [{total:4d}/{len(jobs)}] rb{prb} mcs{mcs}: {status}  "
                  f"(done={done} skip={skip} fail={fail})", flush=True)

    print(f"=== complete: done={done} skip={skip} fail={fail} ===")
    return 0 if fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
