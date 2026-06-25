#!/usr/bin/env python3
"""
Phase 6: Full Experiment — Run all 4 scenarios × 10 seeds, produce comparison.

Scenarios:
  1. fixed    — SUMO default fixed-time signals
  2. webster  — Webster optimal fixed-time (computed once from avg demand)
  3. actuated — SUMO built-in actuated controller
  4. dwqp     — DWQP-ASC (our algorithm)

Usage:
  python 04_experiment.py                  # run all
  python 04_experiment.py --seeds 5        # fewer seeds for quick test
  python 04_experiment.py --scenarios dwqp fixed  # subset
"""

import os
import sys
import csv
import argparse
import xml.etree.ElementTree as ET
from collections import defaultdict

if "SUMO_HOME" in os.environ:
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))
for p in ["/usr/share/sumo/tools", "/usr/local/share/sumo/tools",
          "C:/Program Files (x86)/Eclipse/Sumo/tools"]:
    if os.path.isdir(p):
        sys.path.append(p)
        break

import traci

PROJECT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NET = os.path.join(PROJECT, "network", "ottawa.net.xml")
ROUTES = os.path.join(PROJECT, "demand", "ottawa_trips.rou.xml")
DETECTORS = os.path.join(PROJECT, "config", "detectors.add.xml")
OUTPUT = os.path.join(PROJECT, "output")
os.makedirs(OUTPUT, exist_ok=True)

SIM_END = 3600
SEEDS = list(range(42, 52))  # 10 seeds: 42..51

# Import DWQP-ASC controller
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from importlib import import_module


def run_scenario(scenario: str, seed: int) -> dict:
    """Run one scenario with one seed. Returns metrics dict."""
    
    tripinfo_file = os.path.join(OUTPUT, f"tripinfo_{scenario}_s{seed}.xml")
    
    cmd = [
        "sumo",
        "-n", NET, "-r", ROUTES, "-a", DETECTORS,
        "--step-length", "1.0",
        "--time-to-teleport", "-1",
        "--seed", str(seed),
        "--begin", "0", "--end", str(SIM_END),
        "--tripinfo-output", tripinfo_file,
        "--no-step-log", "true",
    ]
    
    traci.start(cmd)
    tls_ids = traci.trafficlight.getIDList()
    tls_id = tls_ids[0] if tls_ids else None
    all_lanes = list(dict.fromkeys(traci.trafficlight.getControlledLanes(tls_id))) if tls_id else []
    
    # ── Setup scenario-specific control ──
    controller = None
    
    if scenario == "actuated":
        # Switch to SUMO's built-in actuated program if available
        try:
            programs = traci.trafficlight.getAllProgramLogics(tls_id)
            for prog in programs:
                if prog.type == 1:  # actuated type
                    traci.trafficlight.setProgram(tls_id, prog.programID)
                    break
        except Exception:
            pass  # Fall back to default
    
    elif scenario == "webster":
        # Compute Webster optimal once and set fixed durations
        if tls_id:
            _set_webster_timing(tls_id, all_lanes)
    
    elif scenario == "dwqp":
        from _dwqp_module import DWQPController, DWQPParams
        controller = DWQPController(tls_id, DWQPParams())
    
    # scenario == "fixed" → do nothing, use SUMO defaults
    
    # ── Run simulation ──
    total_halted_accum = []
    
    for step in range(SIM_END):
        traci.simulationStep()
        
        if controller:
            controller.step()
        
        total_halted = sum(
            traci.lane.getLastStepHaltingNumber(l) for l in all_lanes
            if _safe_lane(l)
        )
        total_halted_accum.append(total_halted)
    
    total_arrived = traci.simulation.getArrivedNumber()
    traci.close()
    
    # ── Parse tripinfo ──
    delays = []
    try:
        tree = ET.parse(tripinfo_file)
        for trip in tree.getroot().findall("tripinfo"):
            delays.append(float(trip.get("timeLoss", 0)))
    except Exception:
        pass
    
    avg_delay = sum(delays) / len(delays) if delays else 0
    max_delay = max(delays) if delays else 0
    avg_queue = sum(total_halted_accum) / len(total_halted_accum) if total_halted_accum else 0
    throughput = total_arrived / (SIM_END / 3600)
    
    import statistics
    std_delay = statistics.stdev(delays) if len(delays) > 1 else 0
    
    return {
        "scenario": scenario,
        "seed": seed,
        "avg_delay": avg_delay,
        "max_delay": max_delay,
        "std_delay": std_delay,
        "avg_queue": avg_queue,
        "throughput": throughput,
        "vehicles_completed": len(delays),
    }


def _safe_lane(lane):
    try:
        traci.lane.getLastStepHaltingNumber(lane)
        return True
    except Exception:
        return False


def _set_webster_timing(tls_id, lanes):
    """Compute Webster optimal cycle and set fixed timing."""
    # Simple estimation: count lanes per phase, assume moderate flow
    programs = traci.trafficlight.getAllProgramLogics(tls_id)
    if not programs:
        return
    
    prog = programs[0]
    green_phases = [i for i, p in enumerate(prog.phases) if 'G' in p.state]
    n_green = max(1, len(green_phases))
    
    L = n_green * 5  # Lost time estimate
    Y = 0.55  # Moderate demand assumption
    C = (1.5 * L + 5) / (1 - Y)
    C = max(40, min(120, C))
    
    G_total = C - L
    g_each = G_total / n_green
    
    # Modify phase durations
    import copy
    new_prog = copy.deepcopy(prog)
    for i, phase in enumerate(new_prog.phases):
        if 'G' in phase.state:
            phase.duration = g_each
            phase.minDur = g_each
            phase.maxDur = g_each
    
    traci.trafficlight.setProgramLogic(tls_id, new_prog)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=10, help="Number of seeds (default 10)")
    parser.add_argument("--scenarios", nargs="+", default=["fixed", "webster", "actuated", "dwqp"])
    args = parser.parse_args()
    
    seeds = SEEDS[:args.seeds]
    
    # ── Create DWQP module shim ──
    # (So we can import from 03_dwqp_asc.py cleanly)
    dwqp_src = os.path.join(os.path.dirname(os.path.abspath(__file__)), "03_dwqp_asc.py")
    dwqp_shim = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_dwqp_module.py")
    if not os.path.exists(dwqp_shim):
        # Create a simple import shim
        with open(dwqp_shim, "w") as f:
            f.write(f"# Auto-generated shim\n")
            f.write(f"import importlib.util, sys\n")
            f.write(f"spec = importlib.util.spec_from_file_location('dwqp', r'{dwqp_src}')\n")
            f.write(f"mod = importlib.util.module_from_spec(spec)\n")
            f.write(f"spec.loader.exec_module(mod)\n")
            f.write(f"DWQPController = mod.DWQPController\n")
            f.write(f"DWQPParams = mod.DWQPParams\n")
    
    # ── Run experiments ──
    all_results = []
    total_runs = len(args.scenarios) * len(seeds)
    run_num = 0
    
    print(f"\n{'='*60}")
    print(f"  FULL EXPERIMENT: {len(args.scenarios)} scenarios × {len(seeds)} seeds = {total_runs} runs")
    print(f"{'='*60}\n")
    
    for scenario in args.scenarios:
        for seed in seeds:
            run_num += 1
            print(f"[{run_num}/{total_runs}] {scenario} seed={seed}...", end=" ", flush=True)
            
            try:
                result = run_scenario(scenario, seed)
                all_results.append(result)
                print(f"delay={result['avg_delay']:.1f}s  queue={result['avg_queue']:.1f}  "
                      f"throughput={result['throughput']:.0f}")
            except Exception as e:
                print(f"FAILED: {e}")
    
    # ── Save all results ──
    results_file = os.path.join(OUTPUT, "experiment_results.csv")
    with open(results_file, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=all_results[0].keys())
        w.writeheader()
        w.writerows(all_results)
    print(f"\n✓ Results saved → {results_file}")
    
    # ── Print summary table ──
    print(f"\n{'='*70}")
    print(f"  SUMMARY (mean ± std across {len(seeds)} seeds)")
    print(f"{'='*70}")
    print(f"{'Scenario':<12} {'Avg Delay':>12} {'Avg Queue':>12} {'Throughput':>12} {'Max Delay':>12}")
    print(f"{'-'*12} {'-'*12} {'-'*12} {'-'*12} {'-'*12}")
    
    for scenario in args.scenarios:
        sc_results = [r for r in all_results if r["scenario"] == scenario]
        if not sc_results:
            continue
        
        import statistics
        delays = [r["avg_delay"] for r in sc_results]
        queues = [r["avg_queue"] for r in sc_results]
        thrpts = [r["throughput"] for r in sc_results]
        maxds = [r["max_delay"] for r in sc_results]
        
        d_mean, d_std = statistics.mean(delays), statistics.stdev(delays) if len(delays) > 1 else 0
        q_mean = statistics.mean(queues)
        t_mean = statistics.mean(thrpts)
        m_mean = statistics.mean(maxds)
        
        print(f"{scenario:<12} {d_mean:>7.1f}±{d_std:<4.1f} {q_mean:>12.1f} {t_mean:>12.0f} {m_mean:>12.1f}")
    
    print(f"{'='*70}")
    
    # ── Generate comparison plot ──
    try:
        _make_comparison_plot(all_results, args.scenarios, seeds)
    except ImportError:
        print("⚠ matplotlib not available — skipping plots")


def _make_comparison_plot(results, scenarios, seeds):
    import matplotlib.pyplot as plt
    import numpy as np
    
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    fig.suptitle(f"DWQP-ASC vs Baselines ({len(seeds)} seeds)", fontsize=14)
    
    metrics = [
        ("avg_delay", "Average Delay (s/veh)", axes[0]),
        ("avg_queue", "Average Queue (veh)", axes[1]),
        ("throughput", "Throughput (veh/hr)", axes[2]),
    ]
    
    colors = {"fixed": "#e74c3c", "webster": "#f39c12", "actuated": "#3498db", "dwqp": "#2ecc71"}
    
    for metric_key, metric_label, ax in metrics:
        data_by_scenario = {}
        for sc in scenarios:
            vals = [r[metric_key] for r in results if r["scenario"] == sc]
            data_by_scenario[sc] = vals
        
        positions = list(range(len(scenarios)))
        bp = ax.boxplot(
            [data_by_scenario.get(sc, []) for sc in scenarios],
            positions=positions,
            patch_artist=True,
            widths=0.6,
        )
        
        for patch, sc in zip(bp["boxes"], scenarios):
            patch.set_facecolor(colors.get(sc, "gray"))
            patch.set_alpha(0.7)
        
        ax.set_xticks(positions)
        ax.set_xticklabels([s.upper() for s in scenarios], fontsize=10)
        ax.set_ylabel(metric_label)
        ax.grid(axis="y", alpha=0.3)
    
    plt.tight_layout()
    plot_file = os.path.join(OUTPUT, "experiment_comparison.png")
    plt.savefig(plot_file, dpi=150)
    print(f"✓ Comparison plot → {plot_file}")
    plt.close()


if __name__ == "__main__":
    main()
