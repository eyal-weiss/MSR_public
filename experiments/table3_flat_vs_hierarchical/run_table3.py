#!/usr/bin/env python3
"""
Table 3: flat search vs. hierarchical subgoal decomposition
(50-link MSR, two barrier obstacles: scenarios/scenario_50links_2barriers.json,
the scenario shown in the hierarchical-decomposition figure).

Same protocol as the comprehensive suite. It reuses run_single(), BASE_OVERRIDES,
CONFIGS, WEIGHTS and TIMEOUT_SECONDS from
../comprehensive_experiments_2026/experiment_runner.py:
  * flat         = config 4_new_+lazy  (obstacle-aware heuristic + Tiers 1-3, no subgoals)
  * hierarchical = config 5_new_full   (the above + subgoal decomposition)

Deviations from the comprehensive suite, both affecting only the flat runs, which
are expected to fail:
  * --flat-max-memory-mb (default 16000, the RAM of the machine used for the
    paper's experiments) replaces the 25,000 MB cap, which that machine could
    never reach. Flat runs are executed one at a time (--flat-workers 1) so the
    cap fits in RAM next to the hierarchical runs.
  * --flat-reps (default 1). The planner is deterministic, so repetitions of a
    failing run only re-measure the time to hit the limit.

Every run's full planner output is kept (outputs/*.txt.gz), including the
solution's action sequence and states, so the figure can be regenerated from it.

Usage:
    python3 run_table3.py --binary /tmp/msr_main_new
"""
import argparse
import csv
import gzip
import hashlib
import importlib.util
import json
import platform
import statistics
import subprocess
import types
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNNER = HERE.parent / "comprehensive_experiments_2026" / "experiment_runner.py"
SCENARIO = HERE / "scenarios" / "scenario_50links_2barriers.json"
OUT_DIR = HERE / "outputs"
RES_DIR = HERE / "results"

spec = importlib.util.spec_from_file_location("experiment_runner", RUNNER)
er = importlib.util.module_from_spec(spec)
spec.loader.exec_module(er)

FLAT, HIER = "4_new_+lazy", "5_new_full"

# Keep the planner's stdout while leaving run_single() itself untouched.
_current_output_path = {}
def _run_and_save(*args, **kwargs):
    res = subprocess.run(*args, **kwargs)
    with gzip.open(_current_output_path["path"], "wt") as f:
        f.write((res.stdout or "") + (res.stderr or ""))
    return res
er.subprocess = types.SimpleNamespace(run=_run_and_save, TimeoutExpired=subprocess.TimeoutExpired)


def run_task(task):
    config, weight, rep, binary, overrides = task
    _current_output_path["path"] = OUT_DIR / f"{config}_w{weight}_rep{rep}.txt.gz"
    m = er.run_single(binary, str(SCENARIO), weight, overrides)
    return {"config": config, "scenario": SCENARIO.stem, "weight": weight, "rep": rep, **m}


def stop_reason(config, weight, rep):
    """The planner's termination message for a failed run ("A* terminated: ...")."""
    path = OUT_DIR / f"{config}_w{weight}_rep{rep}.txt.gz"
    try:
        lines = gzip.open(path, "rt").read().splitlines()
    except OSError:
        return "no output (killed at subprocess timeout)"
    hits = [l.strip().lstrip("✗").strip() for l in lines if "terminated:" in l]
    if not hits:
        hits = [l.strip().lstrip("✗").strip() for l in lines if l.strip().startswith("✗")]
    return hits[-1][:160] if hits else "(no termination message)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", default=er.NEW_BINARY)
    ap.add_argument("--hier-reps", type=int, default=er.REPETITIONS)
    ap.add_argument("--flat-reps", type=int, default=1)
    ap.add_argument("--flat-max-memory-mb", type=int, default=16000)
    ap.add_argument("--hier-workers", type=int, default=2)
    ap.add_argument("--flat-workers", type=int, default=1)
    args = ap.parse_args()

    OUT_DIR.mkdir(exist_ok=True)
    RES_DIR.mkdir(exist_ok=True)

    flat_over = dict(er.CONFIGS[FLAT]["overrides"], max_memory_mb=args.flat_max_memory_mb)
    hier_over = dict(er.CONFIGS[HIER]["overrides"])
    flat_tasks = [(FLAT, w, r, args.binary, flat_over) for w in er.WEIGHTS for r in range(args.flat_reps)]
    hier_tasks = [(HIER, w, r, args.binary, hier_over) for w in er.WEIGHTS for r in range(args.hier_reps)]

    rows = []
    with ProcessPoolExecutor(max_workers=args.flat_workers) as fpool, \
         ProcessPoolExecutor(max_workers=args.hier_workers) as hpool:
        futs = [fpool.submit(run_task, t) for t in flat_tasks] + [hpool.submit(run_task, t) for t in hier_tasks]
        for fut in as_completed(futs):
            r = fut.result()
            rows.append(r)
            print(f"  done {r['config']:12s} w={r['weight']:<2d} rep={r['rep']}  "
                  f"nodes={r['nodes_expanded']:>10,}  t={r['runtime_s']:7.2f}s  cost={r['cost']}", flush=True)

    rows.sort(key=lambda r: (r["config"], r["weight"], r["rep"]))
    for r in rows:
        r["stop_reason"] = "" if r["goal_found"] else stop_reason(r["config"], r["weight"], r["rep"])

    with open(RES_DIR / "raw_results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=er.FIELDNAMES + ["stop_reason"])
        w.writeheader()
        for r in rows:
            w.writerow({k: r[k] for k in er.FIELDNAMES + ["stop_reason"]})

    summary = []
    for config in (FLAT, HIER):
        for weight in er.WEIGHTS:
            g = [r for r in rows if r["config"] == config and r["weight"] == weight]
            solved = [r for r in g if r["goal_found"]]
            summary.append({
                "config": config, "scenario": SCENARIO.stem, "weight": weight,
                "median_cost": statistics.median([r["cost"] for r in g]),
                "median_nodes": statistics.median([r["nodes_expanded"] for r in g]),
                "median_runtime_s": round(statistics.median([r["runtime_s"] for r in g]), 3),
                "median_memory_mb": statistics.median([r["memory_mb"] for r in g]),
                "solved_ratio": f"{len(solved)}/{len(g)}",
            })
    with open(RES_DIR / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)

    def fmt(s):
        if not s["solved_ratio"].startswith("0/"):
            return f"{int(s['median_nodes']):>9,} {s['median_runtime_s']:>7.2f}s {s['median_cost']:>5.0f}"
        return f"FAIL after {int(s['median_nodes']):,} nodes"
    lines = ["Table 3 re-run: flat vs hierarchical, scenario_50links_2barriers (50 links)",
             f"medians over {args.hier_reps} hierarchical / {args.flat_reps} flat run(s); "
             f"runtimes are wall-clock on this machine", "",
             f"{'w':>3} | {'Flat (config 4)':<32} | {'Hierarchical (config 5): nodes  time  cost':<44}"]
    for weight in er.WEIGHTS:
        f_ = next(s for s in summary if s["config"] == FLAT and s["weight"] == weight)
        h_ = next(s for s in summary if s["config"] == HIER and s["weight"] == weight)
        lines.append(f"{weight:>3} | {fmt(f_):<32} | {fmt(h_)}")
    (RES_DIR / "table3.txt").write_text("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))

    info = {
        "binary": args.binary,
        "binary_sha256": hashlib.sha256(Path(args.binary).read_bytes()).hexdigest(),
        "scenario_sha256": hashlib.sha256(SCENARIO.read_bytes()).hexdigest(),
        "count_all_episodes": er.COUNT_ALL_EPISODES,
        "timeout_s": er.TIMEOUT_SECONDS, "flat_max_memory_mb": args.flat_max_memory_mb,
        "hier_reps": args.hier_reps, "flat_reps": args.flat_reps,
        "workers": {"flat": args.flat_workers, "hierarchical": args.hier_workers},
        "machine": {"platform": platform.platform(), "processor": platform.processor(),
                    "cpu_model": next((l.split(":", 1)[1].strip() for l in open("/proc/cpuinfo")
                                       if l.startswith("model name")), "unknown")},
        "base_overrides": er.BASE_OVERRIDES, "flat_overrides": flat_over, "hier_overrides": hier_over,
    }
    (RES_DIR / "run_info.json").write_text(json.dumps(info, indent=2) + "\n")


if __name__ == "__main__":
    main()
