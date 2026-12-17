#!/usr/bin/env python3
"""Run a command and record the compute it uses: CPU, RAM, NVIDIA GPU and Intel iGPU.

python3 sim/monitor.py --name texture --out RESULTS.jsonl -- dtp texture SESSION

Every ``--interval`` seconds it samples the command's whole process tree (children included):
CPU cores busy, resident RAM, and each process's Intel iGPU render time (/proc/PID/fdinfo,
i915). The NVIDIA GPU is sampled system-wide (load, memory above the idle baseline, power), so
run one measured job at a time. CPU core-seconds are exact (kernel rusage of the whole tree).
Appends one JSON line of totals to ``--out``; with ``--samples CSV`` also writes every sample.
Needs psutil (system python3). CPU energy (RAPL) needs root, so it is not reported.
"""
import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import psutil


def nvidia():
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,power.draw",
                              "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=5).stdout
        u, m, p = [float(x) for x in out.strip().split(",")[:3]]
        return u, m, p
    except Exception:
        return float("nan"), float("nan"), float("nan")


def igpu_ns(pids) -> int:
    """Intel iGPU busy time (ns, all engines) of these processes, from the i915 fdinfo counters."""
    total, seen = 0, set()
    for pid in pids:
        try:
            for fd in os.listdir(f"/proc/{pid}/fdinfo"):
                try:
                    txt = Path(f"/proc/{pid}/fdinfo/{fd}").read_text()
                except OSError:
                    continue
                if "drm-driver:\ti915" not in txt:
                    continue
                cid = next((ln.split()[1] for ln in txt.splitlines() if ln.startswith("drm-client-id")), None)
                if cid in seen:
                    continue
                seen.add(cid)
                total += sum(int(ln.split()[1]) for ln in txt.splitlines() if ln.startswith("drm-engine-"))
        except OSError:
            continue
    return total


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--samples", type=Path, default=None)
    ap.add_argument("--interval", type=float, default=0.5)
    ap.add_argument("--attach", type=int, default=None, help="measure a running PID for --seconds instead")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd and a.cmd[0] == "--" else a.cmd

    _, mem0, _ = nvidia()  # idle baseline of the NVIDIA card
    t0 = time.time()
    if a.attach:
        root, proc = psutil.Process(a.attach), None
    else:
        proc = subprocess.Popen(cmd)
        root = psutil.Process(proc.pid)
    last_cpu: dict = {}
    first_cpu: dict = {}
    ig0 = None
    rows = []
    while True:
        try:
            tree = [root] + root.children(recursive=True)
        except psutil.NoSuchProcess:
            tree = []
        cpu = rss = 0.0
        pids = []
        for p in tree:
            try:
                ct = p.cpu_times()
                c = ct.user + ct.system
                rss += p.memory_info().rss
                pids.append(p.pid)
            except psutil.Error:
                continue
            first_cpu.setdefault(p.pid, c)
            cpu += c - last_cpu.get(p.pid, first_cpu[p.pid] if a.attach else 0.0)
            last_cpu[p.pid] = c
        ig = igpu_ns(pids)
        ig0 = ig if ig0 is None else ig0
        u, m, pw = nvidia()
        rows.append({"t": round(time.time() - t0, 2), "cpu_s": cpu, "rss_gb": rss / 1e9, "igpu_ns": ig,
                     "gpu_util": u, "gpu_mem_mb": m - mem0, "gpu_w": pw})
        done = (proc.poll() is not None) if proc else (time.time() - t0 >= a.seconds or not tree)
        if done:
            break
        time.sleep(a.interval)
    wall = time.time() - t0
    code = proc.returncode if proc else 0

    # CPU cores busy between samples, from the per-process deltas
    cores = []
    for prev, cur in zip(rows, rows[1:]):
        dt = max(cur["t"] - prev["t"], 1e-3)
        cores.append(cur["cpu_s"] / dt)
    cpu_seconds = sum(r["cpu_s"] for r in rows)
    if proc:  # exact: the kernel's totals for the whole (waited) tree, finished children included
        self_ru = psutil.Process().cpu_times()
        cpu_seconds = max(cpu_seconds, self_ru.children_user + self_ru.children_system)
    ig_s = [(b["igpu_ns"] - a_["igpu_ns"]) / 1e9 / max(b["t"] - a_["t"], 1e-3) for a_, b in zip(rows, rows[1:])]
    nv = lambda k: [r[k] for r in rows if r[k] == r[k]]
    energy_wh = sum(r["gpu_w"] * a.interval for r in rows if r["gpu_w"] == r["gpu_w"]) / 3600
    res = {
        "name": a.name, "exit": code, "wall_s": round(wall, 1),
        "cpu_core_seconds": round(cpu_seconds, 1),
        "cpu_cores_avg": round(cpu_seconds / max(wall, 1e-3), 2),
        "cpu_cores_peak": round(max(cores), 2) if cores else 0.0,
        "cpu_pct_of_machine_avg": round(100 * cpu_seconds / max(wall, 1e-3) / psutil.cpu_count(), 1),
        "ram_gb_peak": round(max(r["rss_gb"] for r in rows), 2),
        "ram_gb_avg": round(sum(r["rss_gb"] for r in rows) / len(rows), 2),
        "nvidia_util_avg_pct": round(sum(nv("gpu_util")) / max(len(nv("gpu_util")), 1), 1),
        "nvidia_util_peak_pct": max(nv("gpu_util"), default=0),
        "nvidia_mem_gb_peak": round(max(nv("gpu_mem_mb"), default=0) / 1024, 2),
        "nvidia_power_w_avg": round(sum(nv("gpu_w")) / max(len(nv("gpu_w")), 1), 1),
        "nvidia_energy_wh": round(energy_wh, 2),
        "igpu_busy_avg_pct": round(100 * (rows[-1]["igpu_ns"] - rows[0]["igpu_ns"]) / 1e9 / max(wall, 1e-3), 1),
        "igpu_busy_peak_pct": round(100 * max(ig_s), 1) if ig_s else 0.0,
        "samples": len(rows),
    }
    with open(a.out, "a") as f:
        f.write(json.dumps(res) + "\n")
    if a.samples:
        import csv

        with open(a.samples, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(json.dumps(res), file=sys.stderr)
    sys.exit(code)


if __name__ == "__main__":
    main()
