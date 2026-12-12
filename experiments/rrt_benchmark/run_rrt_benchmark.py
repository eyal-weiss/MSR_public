"""
RRT benchmark: run discrete RRT planner on scenarios solved by the A* baseline.

Usage (from MSR codebase root):
    python3 experiments/rrt_benchmark/run_rrt_benchmark.py
"""

import json
import os
import sys
import time
import signal
import traceback

# ── tkinter mock (not available in this environment) ──
import types
_tk = types.ModuleType('tkinter')
_tk.Tk = type('Tk', (), {'__init__': lambda *a, **k: None, 'withdraw': lambda s: None})
_tk.Frame = type('Frame', (), {'__init__': lambda *a, **k: None})
_tk.Canvas = type('Canvas', (), {'__init__': lambda *a, **k: None})
_tk.Label = type('Label', (), {'__init__': lambda *a, **k: None})
_tk.Button = type('Button', (), {'__init__': lambda *a, **k: None})
_tk.StringVar = type('StringVar', (), {'__init__': lambda *a, **k: None, 'set': lambda s, v: None, 'get': lambda s: ''})
_tk.IntVar = type('IntVar', (), {'__init__': lambda *a, **k: None, 'set': lambda s, v: None, 'get': lambda s: 0})
_tk.DoubleVar = type('DoubleVar', (), {'__init__': lambda *a, **k: None, 'set': lambda s, v: None, 'get': lambda s: 0.0})
_tk.BooleanVar = type('BooleanVar', (), {'__init__': lambda *a, **k: None, 'set': lambda s, v: None, 'get': lambda s: False})
_tk.BOTH = 'both'; _tk.LEFT = 'left'; _tk.RIGHT = 'right'; _tk.TOP = 'top'
_tk.BOTTOM = 'bottom'; _tk.X = 'x'; _tk.Y = 'y'; _tk.YES = 'yes'; _tk.NO = 'no'
_tk.END = 'end'; _tk.NW = 'nw'; _tk.N = 'n'; _tk.W = 'w'; _tk.E = 'e'; _tk.S = 's'
_tk.HORIZONTAL = 'horizontal'; _tk.VERTICAL = 'vertical'; _tk.DISABLED = 'disabled'
_tk.NORMAL = 'normal'; _tk.SUNKEN = 'sunken'; _tk.RAISED = 'raised'; _tk.GROOVE = 'groove'
_tk.CENTER = 'center'
sys.modules['tkinter'] = _tk
_ttk = types.ModuleType('tkinter.ttk')
_ttk.Combobox = type('Combobox', (), {'__init__': lambda *a, **k: None})
_ttk.Scrollbar = type('Scrollbar', (), {'__init__': lambda *a, **k: None})
_ttk.Button = type('Button', (), {'__init__': lambda *a, **k: None})
_ttk.Style = type('Style', (), {'__init__': lambda *a, **k: None})
sys.modules['tkinter.ttk'] = _ttk
_tksimple = types.ModuleType('tkinter.simpledialog')
sys.modules['tkinter.simpledialog'] = _tksimple
_tkfile = types.ModuleType('tkinter.filedialog')
sys.modules['tkinter.filedialog'] = _tkfile
_tkmsg = types.ModuleType('tkinter.messagebox')
sys.modules['tkinter.messagebox'] = _tkmsg

import matplotlib
matplotlib.use('Agg')

# ── paths ──
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CODEBASE_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
sys.path.insert(0, CODEBASE_ROOT)  # so 'python_code' package resolves

from python_code.InputFileHandler import load_json_with_defaults
from python_code.Algorithms.MotionPlanningManager import MotionPlanningManager as MP

# ── scenarios solved by baseline (old, weight=1) ──
SCENARIOS = [
    "bench_20links_00obs",
    "bench_20links_02obs",
    "bench_20links_05obs",
    "bench_20links_10obs",
    "bench_35links_00obs",
    "bench_35links_01obs",
    "bench_35links_06obs",
    "bench_35links_08obs",
    "bench_35links_12obs",
    "bench_50links_06obs",
]

SCENARIO_DIR = os.path.join(CODEBASE_ROOT, 'experiments', 'comprehensive_experiments_2026', 'scenarios')
TIMEOUT = 300  # 5 minutes per scenario

# A* baseline results for comparison (from summary.csv, old/weight=1)
BASELINE = {
    "bench_20links_00obs": {"nodes": 59,   "runtime": 0.005, "cost": 17},
    "bench_20links_02obs": {"nodes": 45,   "runtime": 0.019, "cost": 13},
    "bench_20links_05obs": {"nodes": 31,   "runtime": 0.011, "cost": 9},
    "bench_20links_10obs": {"nodes": 59,   "runtime": 0.019, "cost": 17},
    "bench_35links_00obs": {"nodes": 446,  "runtime": 0.043, "cost": 37},
    "bench_35links_01obs": {"nodes": 5063, "runtime": 1.42,  "cost": 55},
    "bench_35links_06obs": {"nodes": 62691,"runtime": 32.2,  "cost": 73},
    "bench_35links_08obs": {"nodes": 254,  "runtime": 0.17,  "cost": 17},
    "bench_35links_12obs": {"nodes": 95,   "runtime": 0.12,  "cost": 9},
    "bench_50links_06obs": {"nodes": 141092,"runtime":124.3, "cost": 75},
}


class TimeoutError(Exception):
    pass

def timeout_handler(signum, frame):
    raise TimeoutError("Timeout")


def run_single_scenario(scenario_name):
    """Run RRT on one scenario, return results dict."""
    scenario_path = os.path.join(SCENARIO_DIR, scenario_name + '.json')
    if not os.path.exists(scenario_path):
        return {"scenario": scenario_name, "solved": False, "error": "File not found"}

    # Load and override for RRT
    config = load_json_with_defaults(scenario_path)
    config["run_parameters"]["planner"] = "RRT"
    config["run_parameters"]["use_cpp"] = False
    config["run_parameters"]["save_path"] = False
    config["run_parameters"]["save_animation"] = False
    config["run_parameters"]["max_runtime_seconds"] = TIMEOUT
    config["run_parameters"]["logging_level"] = "WARNING"
    # RRT-specific parameters
    config["run_parameters"]["rrt_parameters"] = {
        "max_iterations": 200000,
        "extend_steps": 15,
        "goal_bias": 0.20,
        "random_action_prob": 0.25,
        "seed": 42,
    }

    result = {
        "scenario": scenario_name,
        "solved": False,
        "actions": None,
        "cost": None,
        "expansions": None,
        "tree_size": None,
        "runtime_s": None,
        "error": None,
    }

    try:
        mp = MP(input_file=config, output_file_dir=None)
        mp.preprocess_environment(None)

        # Set timeout via signal
        old_handler = signal.signal(signal.SIGALRM, timeout_handler)
        signal.alarm(TIMEOUT)

        t0 = time.time()
        mp.solve()
        elapsed = time.time() - t0

        signal.alarm(0)
        signal.signal(signal.SIGALRM, old_handler)

        if mp.actions is not None and len(mp.actions) > 0:
            result["solved"] = True
            result["actions"] = len(mp.actions)
            result["cost"] = mp.solution_cost
            result["expansions"] = mp.number_of_expanded_nodes
            result["tree_size"] = len(mp.planner._tree_nodes) if hasattr(mp.planner, '_tree_nodes') else None
            result["runtime_s"] = round(elapsed, 2)
        else:
            result["solved"] = False
            result["expansions"] = mp.number_of_expanded_nodes
            result["tree_size"] = len(mp.planner._tree_nodes) if hasattr(mp.planner, '_tree_nodes') else None
            result["runtime_s"] = round(elapsed, 2)

    except TimeoutError:
        result["error"] = "TIMEOUT (300s)"
        result["runtime_s"] = TIMEOUT
        # Try to capture tree size
        try:
            result["tree_size"] = len(mp.planner._tree_nodes)
            result["expansions"] = mp.planner.number_of_expanded_nodes
        except:
            pass
    except Exception as e:
        result["error"] = str(e)[:200]
        traceback.print_exc()

    return result


def main():
    print("=" * 80)
    print("RRT Benchmark — Discrete RRT on baseline-solved scenarios")
    print(f"Timeout: {TIMEOUT}s per scenario  |  Scenarios: {len(SCENARIOS)}")
    print("=" * 80)

    results = []
    for i, name in enumerate(SCENARIOS, 1):
        print(f"\n[{i}/{len(SCENARIOS)}] {name} ...")
        r = run_single_scenario(name)
        results.append(r)

        status = "SOLVED" if r["solved"] else ("TIMEOUT" if r.get("error","").startswith("TIMEOUT") else "FAILED")
        print(f"  → {status}  |  actions={r['actions']}  cost={r['cost']}  "
              f"expansions={r['expansions']}  tree={r['tree_size']}  time={r['runtime_s']}s")
        if r.get("error"):
            print(f"  → error: {r['error']}")

    # ── Summary table ──
    print("\n" + "=" * 110)
    print(f"{'Scenario':<25} {'Status':<8} {'Actions':>8} {'Cost':>8} {'Expansions':>12} "
          f"{'Tree':>10} {'Time(s)':>10}  |  {'A* nodes':>10} {'A* time':>10} {'A* cost':>8}")
    print("-" * 110)
    solved_count = 0
    for r in results:
        status = "OK" if r["solved"] else "FAIL"
        if r["solved"]:
            solved_count += 1
        bl = BASELINE.get(r["scenario"], {})
        print(f"{r['scenario']:<25} {status:<8} {str(r['actions'] or '-'):>8} {str(r['cost'] or '-'):>8} "
              f"{str(r['expansions'] or '-'):>12} {str(r['tree_size'] or '-'):>10} "
              f"{str(r['runtime_s'] or '-'):>10}  |  {str(bl.get('nodes','-')):>10} "
              f"{str(bl.get('runtime','-')):>10} {str(bl.get('cost','-')):>8}")
    print("-" * 110)
    print(f"Solved: {solved_count}/{len(SCENARIOS)}")
    print("=" * 110)

    # Save results to JSON
    out_dir = os.path.join(SCRIPT_DIR, 'results')
    os.makedirs(out_dir, exist_ok=True)
    out_file = os.path.join(out_dir, 'rrt_benchmark_results.json')
    with open(out_file, 'w') as f:
        json.dump({"scenarios": results, "baseline": BASELINE}, f, indent=2)
    print(f"\nResults saved to: {out_file}")


if __name__ == "__main__":
    main()
