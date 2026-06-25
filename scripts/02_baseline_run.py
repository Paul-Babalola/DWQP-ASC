#!/usr/bin/env python3
"""
Phase 2 — Step 2: Run Baseline Fixed-Time Simulation & Collect Metrics

This script:
  1. Runs the full 3600s simulation with SUMO's default fixed-time signals
  2. Collects per-step metrics: queue lengths, vehicle counts, detector data
  3. Parses tripinfo.xml for per-vehicle delay
  4. Produces summary statistics and saves plots to output/

Usage:
  python 02_baseline_run.py              # single run, seed=42
  python 02_baseline_run.py --seed 123   # custom seed
  python 02_baseline_run.py --gui        # with SUMO GUI
"""

import os
import sys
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

# ── Paths ────────────────────────────────────────────────────────────────
PROJECT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NET = os.path.join(PROJECT, "network", "ottawa.net.xml")
ROUTES = os.path.join(PROJECT, "demand", "ottawa_trips.rou.xml")
DETECTORS = os.path.join(PROJECT, "config", "detectors.add.xml")
OUTPUT = os.path.join(PROJECT, "output")
os.makedirs(OUTPUT, exist_ok=True)

SIM_END = 3600  # 1 hour


def run_baseline(seed: int = 42, use_gui: bool = False):
    """Run full baseline simulation and collect step-by-step metrics."""
    
    sumo_bin = "sumo-gui" if use_gui else "sumo"
    tripinfo_file = os.path.join(OUTPUT, f"tripinfo_baseline_s{seed}.xml")
    
    cmd = [
        sumo_bin,
        "-n", NET,
        "-r", ROUTES,
        "-a", DETECTORS,
        "--step-length", "1.0",
        "--time-to-teleport", "-1",
        "--seed", str(seed),
        "--begin", "0",
        "--end", str(SIM_END),
        "--tripinfo-output", tripinfo_file,
        "--no-step-log", "true",
    ]
    
    print(f"Starting baseline simulation (seed={seed}, duration={SIM_END}s)...")
    traci.start(cmd)
    
    # ── Discover TLS and lanes ──
    tls_ids = traci.trafficlight.getIDList()
    if not tls_ids:
        print("✗ No traffic lights! Aborting.")
        traci.close()
        return
    
    tls_id = tls_ids[0]
    controlled_lanes = list(dict.fromkeys(traci.trafficlight.getControlledLanes(tls_id)))
    det_ids = traci.inductionloop.getIDList()
    
    print(f"  TLS: {tls_id} ({len(controlled_lanes)} lanes, {len(det_ids)} detectors)")
    
    # ── Data collection arrays ──
    step_data = {
        "time": [],
        "total_vehicles": [],
        "total_halted": [],
        "phase": [],
        "queue_per_lane": defaultdict(list),  # lane_id → [counts...]
    }
    
    # ── Simulation loop ──
    step = 0
    while step < SIM_END:
        traci.simulationStep()
        step += 1
        
        # Collect data every second
        current_phase = traci.trafficlight.getPhase(tls_id)
        
        total_veh = 0
        total_halted = 0
        for lane in controlled_lanes:
            try:
                veh = traci.lane.getLastStepVehicleNumber(lane)
                halted = traci.lane.getLastStepHaltingNumber(lane)
                total_veh += veh
                total_halted += halted
                step_data["queue_per_lane"][lane].append(halted)
            except traci.TraCIException:
                step_data["queue_per_lane"][lane].append(0)
        
        step_data["time"].append(step)
        step_data["total_vehicles"].append(total_veh)
        step_data["total_halted"].append(total_halted)
        step_data["phase"].append(current_phase)
        
        # Progress indicator
        if step % 600 == 0:
            print(f"  t={step:>4}s | vehicles={total_veh:>3} | halted={total_halted:>3} | phase={current_phase}")
    
    # ── Final counts ──
    total_departed = traci.simulation.getDepartedNumber()
    total_arrived = traci.simulation.getArrivedNumber()
    
    traci.close()
    print(f"\nSimulation complete.")
    print(f"  Departed: {total_departed}")
    print(f"  Arrived:  {total_arrived}")
    print(f"  Throughput: {total_arrived} veh / {SIM_END/3600:.1f} hr = {total_arrived/(SIM_END/3600):.0f} veh/hr")
    
    # ── Parse tripinfo for delay ──
    print(f"\nParsing {tripinfo_file}...")
    delays = parse_tripinfo(tripinfo_file)
    
    if delays:
        avg_delay = sum(delays) / len(delays)
        max_delay = max(delays)
        import statistics
        std_delay = statistics.stdev(delays) if len(delays) > 1 else 0
        
        print(f"\n{'='*50}")
        print(f"  BASELINE RESULTS (seed={seed})")
        print(f"{'='*50}")
        print(f"  Vehicles completed:   {len(delays)}")
        print(f"  Avg delay:            {avg_delay:.1f} s/veh")
        print(f"  Std delay:            {std_delay:.1f} s")
        print(f"  Max delay:            {max_delay:.1f} s")
        print(f"  Throughput:           {total_arrived/(SIM_END/3600):.0f} veh/hr")
        print(f"  Avg queue (halted):   {sum(step_data['total_halted'])/len(step_data['total_halted']):.1f} veh")
        print(f"{'='*50}")
        
        # ── Save results ──
        save_results(seed, delays, step_data, total_arrived)
        
        # ── Try to make plots ──
        try:
            make_plots(seed, delays, step_data)
        except ImportError:
            print("⚠ matplotlib not installed — skipping plots.")
            print("  Install with: pip install matplotlib")
    else:
        print("⚠ No trip data found. Vehicles may not have completed their trips.")
        print("  Try increasing SIM_END or checking your demand file.")


def parse_tripinfo(filepath: str) -> list:
    """Parse SUMO tripinfo XML and extract per-vehicle delay (timeLoss)."""
    delays = []
    try:
        tree = ET.parse(filepath)
        for trip in tree.getroot().findall("tripinfo"):
            time_loss = float(trip.get("timeLoss", 0))
            delays.append(time_loss)
    except (FileNotFoundError, ET.ParseError) as e:
        print(f"  ⚠ Could not parse tripinfo: {e}")
    return delays


def save_results(seed, delays, step_data, total_arrived):
    """Save raw results to CSV for later comparison."""
    import csv
    
    # Per-vehicle delays
    delay_file = os.path.join(OUTPUT, f"delays_baseline_s{seed}.csv")
    with open(delay_file, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["vehicle_index", "delay_s"])
        for i, d in enumerate(delays):
            w.writerow([i, f"{d:.2f}"])
    print(f"  Saved delays → {delay_file}")
    
    # Per-step queue data
    queue_file = os.path.join(OUTPUT, f"queues_baseline_s{seed}.csv")
    with open(queue_file, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "total_vehicles", "total_halted", "phase"])
        for i in range(len(step_data["time"])):
            w.writerow([
                step_data["time"][i],
                step_data["total_vehicles"][i],
                step_data["total_halted"][i],
                step_data["phase"][i],
            ])
    print(f"  Saved queues → {queue_file}")


def make_plots(seed, delays, step_data):
    """Generate baseline analysis plots."""
    import matplotlib.pyplot as plt
    
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    fig.suptitle(f"Baseline Fixed-Time Results (seed={seed})", fontsize=14)
    
    # 1. Delay histogram
    ax = axes[0, 0]
    ax.hist(delays, bins=30, color="steelblue", edgecolor="white", alpha=0.8)
    ax.axvline(sum(delays)/len(delays), color="red", linestyle="--", label=f"Mean={sum(delays)/len(delays):.1f}s")
    ax.set_xlabel("Delay (s)")
    ax.set_ylabel("Vehicles")
    ax.set_title("Per-Vehicle Delay Distribution")
    ax.legend()
    
    # 2. Queue over time
    ax = axes[0, 1]
    ax.plot(step_data["time"], step_data["total_halted"], color="coral", linewidth=0.5)
    # Smoothed
    window = 30
    if len(step_data["total_halted"]) > window:
        smoothed = [sum(step_data["total_halted"][max(0,i-window):i+1]) / 
                    min(i+1, window) for i in range(len(step_data["total_halted"]))]
        ax.plot(step_data["time"], smoothed, color="darkred", linewidth=1.5, label="30s avg")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Halted Vehicles")
    ax.set_title("Queue Length Over Time")
    ax.legend()
    
    # 3. Vehicles in network over time
    ax = axes[1, 0]
    ax.plot(step_data["time"], step_data["total_vehicles"], color="seagreen", linewidth=0.5)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Vehicles on Controlled Lanes")
    ax.set_title("Traffic Volume Over Time")
    
    # 4. Phase changes over time (first 300s to see pattern)
    ax = axes[1, 1]
    t_show = min(300, len(step_data["time"]))
    ax.step(step_data["time"][:t_show], step_data["phase"][:t_show], color="purple", linewidth=1)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Phase Index")
    ax.set_title("Signal Phase Changes (first 300s)")
    
    plt.tight_layout()
    plot_file = os.path.join(OUTPUT, f"baseline_plots_s{seed}.png")
    plt.savefig(plot_file, dpi=150)
    print(f"  Saved plots → {plot_file}")
    plt.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run baseline fixed-time simulation")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    parser.add_argument("--gui", action="store_true", help="Launch SUMO GUI")
    args = parser.parse_args()
    
    run_baseline(seed=args.seed, use_gui=args.gui)
