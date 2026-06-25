#!/usr/bin/env python3
"""
Phase 2 — Step 1: Verify TraCI Connection & Auto-Generate Detectors

This script:
  1. Connects Python to SUMO via TraCI
  2. Discovers all traffic lights and their incoming lanes
  3. Auto-generates induction loop detectors on every incoming lane
  4. Runs 100 timesteps and prints live data to confirm everything works

Usage:
  python 01_verify_traci.py          # headless mode
  python 01_verify_traci.py --gui    # with SUMO GUI
"""

import os
import sys
import argparse
import xml.etree.ElementTree as ET

# ── Locate SUMO ──────────────────────────────────────────────────────────
if "SUMO_HOME" in os.environ:
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))
else:
    print("⚠ SUMO_HOME not set. Trying default paths...")
    for p in ["/usr/share/sumo/tools", "/usr/local/share/sumo/tools",
              "C:/Program Files (x86)/Eclipse/Sumo/tools"]:
        if os.path.isdir(p):
            sys.path.append(p)
            break

try:
    import traci
    import sumolib
except ImportError:
    print("✗ Cannot import traci/sumolib.")
    print("  Set SUMO_HOME:  export SUMO_HOME=/path/to/sumo")
    sys.exit(1)

# ── Config ───────────────────────────────────────────────────────────────
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NET_FILE = os.path.join(PROJECT_ROOT, "network", "ottawa.net.xml")
ROUTE_FILE = os.path.join(PROJECT_ROOT, "demand", "ottawa_trips.rou.xml")
DET_FILE = os.path.join(PROJECT_ROOT, "config", "detectors.add.xml")
SUMOCFG = os.path.join(PROJECT_ROOT, "config", "ottawa.sumocfg")


def generate_detectors(net_file: str, output_file: str, distance: float = 50.0):
    """
    Auto-generate E1 induction loop detectors on all incoming lanes
    of all traffic lights, placed `distance` meters before the stop line.
    """
    net = sumolib.net.readNet(net_file)
    
    root = ET.Element("additional")
    det_id = 0
    
    for tls in net.getTrafficLights():
        tls_id = tls.getID()
        # Get all incoming lanes for this TLS
        connections = tls.getConnections()
        seen_lanes = set()
        
        for conn in connections:
            in_lane = conn[0]  # incoming lane object
            lane_id = in_lane.getID()
            
            if lane_id in seen_lanes:
                continue
            seen_lanes.add(lane_id)
            
            # Place detector `distance` meters from end of lane
            lane_length = in_lane.getLength()
            pos = max(0, lane_length - distance)
            
            det = ET.SubElement(root, "inductionLoop")
            det.set("id", f"det_{det_id}")
            det.set("lane", lane_id)
            det.set("pos", f"{pos:.1f}")
            det.set("freq", "60")  # aggregate every 60s
            det.set("file", "../output/detector_output.xml")
            
            det_id += 1
    
    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    tree.write(output_file, xml_declaration=True, encoding="UTF-8")
    print(f"✓ Generated {det_id} detectors → {output_file}")
    return det_id


def run_verification(use_gui: bool = False):
    """Connect to SUMO, step 100 times, print diagnostics."""
    
    sumo_binary = "sumo-gui" if use_gui else "sumo"
    
    cmd = [
        sumo_binary,
        "-n", NET_FILE,
        "-r", ROUTE_FILE,
        "-a", DET_FILE,
        "--step-length", "1.0",
        "--time-to-teleport", "-1",
        "--no-step-log", "true",
        "--begin", "0",
        "--end", "200",
    ]
    
    print(f"\n── Starting SUMO ({sumo_binary}) ──")
    traci.start(cmd)
    
    # ── Discover traffic lights ──
    tls_ids = traci.trafficlight.getIDList()
    print(f"\n✓ Connected! Found {len(tls_ids)} traffic light(s): {tls_ids}")
    
    if not tls_ids:
        print("✗ No traffic lights found! Check your network in netedit.")
        traci.close()
        return
    
    tls_id = tls_ids[0]  # Use the first (primary) traffic light
    
    # ── Print TLS info ──
    programs = traci.trafficlight.getAllProgramLogics(tls_id)
    if programs:
        prog = programs[0]
        print(f"\n── Traffic Light: {tls_id} ──")
        print(f"   Program ID: {prog.programID}")
        print(f"   Number of phases: {len(prog.phases)}")
        for i, phase in enumerate(prog.phases):
            print(f"   Phase {i}: state='{phase.state}' duration={phase.duration}s "
                  f"minDur={phase.minDur}s maxDur={phase.maxDur}s")
    
    # ── Discover detectors ──
    det_ids = traci.inductionloop.getIDList()
    print(f"\n✓ Found {len(det_ids)} induction loop detector(s)")
    
    # ── Discover lanes ──
    controlled_lanes = traci.trafficlight.getControlledLanes(tls_id)
    unique_lanes = list(dict.fromkeys(controlled_lanes))  # preserve order, remove dupes
    print(f"✓ TLS '{tls_id}' controls {len(unique_lanes)} unique incoming lanes")
    
    # ── Step through simulation ──
    print(f"\n── Running 100 timesteps ──")
    print(f"{'Step':>6} {'Phase':>6} {'Vehicles':>9} {'Halted':>7} {'Detectors':>10}")
    print("-" * 45)
    
    for step in range(100):
        traci.simulationStep()
        
        if step % 10 == 0:  # Print every 10 steps
            current_phase = traci.trafficlight.getPhase(tls_id)
            
            # Count vehicles and halted vehicles on controlled lanes
            total_veh = 0
            total_halted = 0
            for lane in unique_lanes:
                try:
                    total_veh += traci.lane.getLastStepVehicleNumber(lane)
                    total_halted += traci.lane.getLastStepHaltingNumber(lane)
                except traci.TraCIException:
                    pass
            
            # Read detector data
            det_count = 0
            for det in det_ids[:4]:  # Just show first 4
                try:
                    det_count += traci.inductionloop.getLastStepVehicleNumber(det)
                except traci.TraCIException:
                    pass
            
            print(f"{step:>6} {current_phase:>6} {total_veh:>9} {total_halted:>7} {det_count:>10}")
    
    # ── Summary ──
    departed = traci.simulation.getDepartedNumber()
    arrived = traci.simulation.getArrivedNumber()
    print(f"\n── Summary after 100 steps ──")
    print(f"   Total departed: {departed}")
    print(f"   Total arrived:  {arrived}")
    print(f"   Still in network: {departed - arrived}")
    
    traci.close()
    print("\n✓ TraCI verification complete! Everything is working.")
    print("\nNEXT: Run  python 02_baseline_run.py  for the full baseline experiment.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Verify SUMO + TraCI setup")
    parser.add_argument("--gui", action="store_true", help="Launch SUMO with GUI")
    args = parser.parse_args()
    
    # ── Step 1: Check files exist ──
    print("── Checking project files ──")
    for label, path in [("Network", NET_FILE), ("Routes", ROUTE_FILE)]:
        if os.path.isfile(path):
            print(f"  ✓ {label}: {path}")
        else:
            print(f"  ✗ {label}: {path} NOT FOUND")
            if label == "Network":
                print("    Run: cd network/ && bash build_network.sh")
            else:
                print("    Run: cd demand/ && bash generate_demand.sh")
            sys.exit(1)
    
    # ── Step 2: Auto-generate detectors ──
    print("\n── Generating detectors ──")
    n_det = generate_detectors(NET_FILE, DET_FILE)
    if n_det == 0:
        print("⚠ No detectors generated — network may have no traffic lights.")
        print("  Open netedit and add a traffic light to your intersection.")
    
    # ── Step 3: Run verification ──
    run_verification(use_gui=args.gui)
