#!/usr/bin/env python3
"""
Phase 3–5: DWQP-ASC (Delay-Weighted Queue-Pressure Adaptive Signal Control)

The three components:
  1. Dynamic Webster Cycle Engine     — recalculates cycle length every N cycles
  2. Delay-Weighted Pressure Alloc.   — distributes green time by WP_i = Q_i*(1+α*W̄_i)
  3. Queue Growth Urgency Monitor     — truncates green if non-served queue grows too fast

Usage:
  python 03_dwqp_asc.py                # run DWQP-ASC, seed=42
  python 03_dwqp_asc.py --seed 99      # custom seed
  python 03_dwqp_asc.py --gui          # with SUMO GUI (slower but visual)
  python 03_dwqp_asc.py --no-urgency   # disable Component 3 for ablation
"""

import os
import sys
import math
import argparse
import xml.etree.ElementTree as ET
from collections import defaultdict
from dataclasses import dataclass, field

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

SIM_END = 3600


# ══════════════════════════════════════════════════════════════════════════
# DWQP-ASC PARAMETERS
# ══════════════════════════════════════════════════════════════════════════
@dataclass
class DWQPParams:
    """All tunable parameters for DWQP-ASC."""
    # Component 1: Dynamic Webster
    N: int = 3              # Recalculate cycle every N cycles
    L: float = 12.0         # Total lost time per cycle (seconds) — sum of intergreens
    s_i: float = 1800.0     # Saturation flow rate (veh/hr/lane)
    C_min: float = 40.0     # Minimum cycle length (seconds)
    C_max: float = 120.0    # Maximum cycle length (seconds)
    
    # Component 2: Delay-Weighted Pressure
    alpha: float = 0.05     # Delay sensitivity (s⁻¹). 0 = pure queue-proportional
    g_min: float = 10.0     # Minimum green time per phase (seconds)
    g_max: float = 60.0     # Maximum green time per phase (seconds)
    
    # Component 3: Queue Growth Urgency
    tau: float = 10.0       # Monitoring window for growth rate (seconds)
    upsilon_thresh: float = 2.0  # Queue growth rate threshold (veh/s)
    enable_urgency: bool = True  # Can disable for ablation study
    
    # Yellow/all-red
    yellow_time: float = 3.0
    all_red_time: float = 2.0


# ══════════════════════════════════════════════════════════════════════════
# PHASE INFO
# ══════════════════════════════════════════════════════════════════════════
@dataclass
class PhaseInfo:
    """Tracks state for one signal phase."""
    index: int              # Phase index in the TLS program
    state_string: str       # e.g., "GGrrrrGGrrrr"
    controlled_lanes: list  # Lanes that get green in this phase
    green_duration: float = 30.0  # Computed green time
    
    # Runtime accumulators
    flow_count: int = 0     # Vehicles counted during this phase's green
    green_elapsed: float = 0.0


# ══════════════════════════════════════════════════════════════════════════
# DWQP-ASC CONTROLLER
# ══════════════════════════════════════════════════════════════════════════
class DWQPController:
    """
    Delay-Weighted Queue-Pressure Adaptive Signal Control.
    
    Connects to a single traffic light and controls its phases using
    the three-component algorithm.
    """
    
    def __init__(self, tls_id: str, params: DWQPParams = None):
        self.tls_id = tls_id
        self.p = params or DWQPParams()
        
        # ── Discover TLS structure ──
        self.programs = traci.trafficlight.getAllProgramLogics(tls_id)
        self.original_program = self.programs[0]
        
        # Identify GREEN phases (non-yellow, non-all-red)
        self.green_phases = []
        self.all_phase_states = []
        all_controlled = traci.trafficlight.getControlledLanes(tls_id)
        
        for i, phase in enumerate(self.original_program.phases):
            self.all_phase_states.append(phase.state)
            # A phase is "green" if it contains 'G' or 'g' (not just yellow/red)
            if 'G' in phase.state or 'g' in phase.state:
                # Find which lanes get green
                green_lanes = []
                for j, signal in enumerate(phase.state):
                    if signal in ('G', 'g') and j < len(all_controlled):
                        lane = all_controlled[j]
                        if lane not in green_lanes:
                            green_lanes.append(lane)
                
                if green_lanes:
                    self.green_phases.append(PhaseInfo(
                        index=i,
                        state_string=phase.state,
                        controlled_lanes=green_lanes,
                    ))
        
        self.num_phases = len(self.green_phases)
        print(f"  DWQP-ASC: Found {self.num_phases} green phases for TLS '{tls_id}'")
        for gp in self.green_phases:
            print(f"    Phase {gp.index}: {len(gp.controlled_lanes)} lanes, state={gp.state_string[:20]}...")
        
        # All unique incoming lanes (for urgency monitoring)
        self.all_incoming_lanes = list(dict.fromkeys(all_controlled))
        
        # ── State variables ──
        self.cycle_length = self._webster_cycle(initial=True)
        self.cycle_count = 0
        self.current_phase_idx = 0  # Index into self.green_phases
        self.phase_start_time = 0.0
        self.in_transition = False  # True during yellow/all-red
        self.transition_end_time = 0.0
        
        # Component 1 accumulators
        self.epoch_flow = defaultdict(int)  # phase_idx → vehicle count
        self.epoch_time = 0.0
        
        # Component 3 queue history
        self.queue_history = defaultdict(list)  # lane → [Q(t-tau), ..., Q(t)]
        
        # Logging
        self.urgency_triggers = 0
        self.cycle_lengths_log = [self.cycle_length]
        
        # ── Set initial green durations and start ──
        self._allocate_green_times()
        self._activate_phase(0)
        
        print(f"  Initial cycle length: {self.cycle_length:.1f}s")
        print(f"  Initial green splits: {[f'{gp.green_duration:.1f}s' for gp in self.green_phases]}")
    
    # ──────────────────────────────────────────────────────────────────────
    # COMPONENT 1: Dynamic Webster Cycle Engine
    # ──────────────────────────────────────────────────────────────────────
    def _webster_cycle(self, initial: bool = False) -> float:
        """
        Compute optimal cycle length using Webster's formula.
        C = (1.5*L + 5) / (1 - Y)
        
        If initial=True, uses a default Y estimate.
        Otherwise, uses observed flow ratios from the last N cycles.
        """
        if initial:
            # Estimate: assume 60% capacity utilization
            Y = 0.6
        else:
            # Compute Y from observed flows
            if self.epoch_time <= 0:
                return self.cycle_length  # No data yet, keep current
            
            Y = 0.0
            for i, gp in enumerate(self.green_phases):
                # Flow rate in veh/hr
                q_i = (self.epoch_flow.get(i, 0) / self.epoch_time) * 3600.0
                # Number of lanes serving this phase
                n_lanes = max(1, len(gp.controlled_lanes))
                # Critical flow ratio
                y_i = q_i / (self.p.s_i * n_lanes)
                Y += y_i
        
        # Safety: Y must be < 1 for Webster to work
        Y = min(Y, 0.95)
        Y = max(Y, 0.1)  # Avoid unreasonably short cycles
        
        C = (1.5 * self.p.L + 5.0) / (1.0 - Y)
        C = max(self.p.C_min, min(self.p.C_max, C))
        
        return C
    
    # ──────────────────────────────────────────────────────────────────────
    # COMPONENT 2: Delay-Weighted Pressure Green Allocation
    # ──────────────────────────────────────────────────────────────────────
    def _allocate_green_times(self):
        """
        Distribute available green time across phases proportional to
        weighted pressure: WP_i = Q_i * (1 + α * W̄_i)
        """
        G_total = self.cycle_length - self.p.L
        G_total = max(G_total, self.num_phases * self.p.g_min)  # Safety floor
        
        # Read current queue and waiting time for each phase
        weighted_pressures = []
        for gp in self.green_phases:
            Q_i = 0  # Total queue length for this phase's lanes
            W_i = 0  # Estimated mean waiting time
            
            for lane in gp.controlled_lanes:
                try:
                    halted = traci.lane.getLastStepHaltingNumber(lane)
                    Q_i += halted
                    
                    # Estimate waiting time from mean speed:
                    # If vehicles are halted, their wait ≈ time since last movement
                    # We approximate using occupancy: higher occupancy = longer waits
                    occupancy = traci.lane.getLastStepOccupancy(lane)
                    # Rough heuristic: occupancy% × scaling factor → seconds
                    # At 100% occupancy, estimate ~30s average wait
                    W_lane = occupancy * 0.3  # occupancy is 0-100, so max ~30s
                    W_i = max(W_i, W_lane)
                except traci.TraCIException:
                    pass
            
            # Weighted pressure
            WP_i = Q_i * (1.0 + self.p.alpha * W_i)
            # Even empty phases get a small floor to prevent starvation
            WP_i = max(WP_i, 0.1)
            weighted_pressures.append(WP_i)
        
        WP_total = sum(weighted_pressures)
        
        # Allocate green proportionally
        allocated = []
        for i, wp in enumerate(weighted_pressures):
            g_i = (wp / WP_total) * G_total if WP_total > 0 else G_total / self.num_phases
            g_i = max(self.p.g_min, min(self.p.g_max, g_i))
            allocated.append(g_i)
        
        # Normalize so sum = G_total (adjust largest phase to absorb rounding)
        alloc_sum = sum(allocated)
        if alloc_sum != G_total and allocated:
            diff = G_total - alloc_sum
            max_idx = allocated.index(max(allocated))
            allocated[max_idx] += diff
            allocated[max_idx] = max(self.p.g_min, allocated[max_idx])
        
        # Apply
        for i, gp in enumerate(self.green_phases):
            gp.green_duration = allocated[i]
    
    # ──────────────────────────────────────────────────────────────────────
    # COMPONENT 3: Queue Growth Urgency Monitor
    # ──────────────────────────────────────────────────────────────────────
    def _check_urgency(self, current_time: float) -> bool:
        """
        Check if any non-served phase has queue growing faster than threshold.
        Returns True if urgency triggered (should truncate current green).
        """
        if not self.p.enable_urgency:
            return False
        
        current_gp = self.green_phases[self.current_phase_idx]
        current_green_lanes = set(current_gp.controlled_lanes)
        
        for gp in self.green_phases:
            if gp.index == current_gp.index:
                continue  # Skip the currently-green phase
            
            for lane in gp.controlled_lanes:
                if lane in current_green_lanes:
                    continue
                
                history = self.queue_history.get(lane, [])
                if len(history) < int(self.p.tau):
                    continue
                
                Q_now = history[-1]
                Q_past = history[-int(self.p.tau)]
                growth_rate = (Q_now - Q_past) / self.p.tau
                
                if growth_rate > self.p.upsilon_thresh:
                    return True
        
        return False
    
    # ──────────────────────────────────────────────────────────────────────
    # PHASE MANAGEMENT
    # ──────────────────────────────────────────────────────────────────────
    def _activate_phase(self, phase_idx: int):
        """Set the traffic light to the specified green phase."""
        self.current_phase_idx = phase_idx
        gp = self.green_phases[phase_idx]
        
        # Use setRedYellowGreenState for direct control
        traci.trafficlight.setRedYellowGreenState(self.tls_id, gp.state_string)
        self.phase_start_time = traci.simulation.getTime()
        gp.green_elapsed = 0.0
    
    def _start_transition(self, next_phase_idx: int):
        """Begin yellow → all-red transition to next phase."""
        self.in_transition = True
        current_time = traci.simulation.getTime()
        self.transition_end_time = current_time + self.p.yellow_time + self.p.all_red_time
        self._next_phase_after_transition = next_phase_idx
        
        # Set yellow state: replace G/g with 'y' in current state
        current_state = self.green_phases[self.current_phase_idx].state_string
        yellow_state = ""
        for c in current_state:
            if c in ('G', 'g'):
                yellow_state += 'y'
            else:
                yellow_state += c
        traci.trafficlight.setRedYellowGreenState(self.tls_id, yellow_state)
    
    def _advance_to_next_phase(self):
        """Move to the next green phase in sequence (wrapping around)."""
        next_idx = (self.current_phase_idx + 1) % self.num_phases
        self._start_transition(next_idx)
    
    # ──────────────────────────────────────────────────────────────────────
    # MAIN STEP FUNCTION — Called every simulation second
    # ──────────────────────────────────────────────────────────────────────
    def step(self):
        """
        Main control function. Call this once per simulation timestep.
        """
        current_time = traci.simulation.getTime()
        
        # ── Update queue history for all lanes (for Component 3) ──
        for lane in self.all_incoming_lanes:
            try:
                q = traci.lane.getLastStepHaltingNumber(lane)
            except traci.TraCIException:
                q = 0
            hist = self.queue_history[lane]
            hist.append(q)
            # Keep only last 60s of history
            if len(hist) > 60:
                hist.pop(0)
        
        # ── Update flow accumulators (for Component 1) ──
        current_gp = self.green_phases[self.current_phase_idx]
        for lane in current_gp.controlled_lanes:
            try:
                count = traci.lane.getLastStepVehicleNumber(lane)
                self.epoch_flow[self.current_phase_idx] += count
            except traci.TraCIException:
                pass
        self.epoch_time += 1.0
        
        # ── Handle transition (yellow/all-red) ──
        if self.in_transition:
            if current_time >= self.transition_end_time:
                # Transition complete → activate next green phase
                self.in_transition = False
                next_idx = self._next_phase_after_transition
                
                # Check if we just completed a full cycle
                if next_idx == 0:
                    self.cycle_count += 1
                    
                    # ── COMPONENT 1: Recalculate cycle every N cycles ──
                    if self.cycle_count >= self.p.N:
                        old_C = self.cycle_length
                        self.cycle_length = self._webster_cycle(initial=False)
                        self.cycle_lengths_log.append(self.cycle_length)
                        
                        if abs(self.cycle_length - old_C) > 1.0:
                            pass  # Cycle length changed — new splits will reflect this
                        
                        # Reset accumulators
                        self.epoch_flow.clear()
                        self.epoch_time = 0.0
                        self.cycle_count = 0
                    
                    # ── COMPONENT 2: Reallocate green times ──
                    self._allocate_green_times()
                
                self._activate_phase(next_idx)
            else:
                # Still in yellow/all-red — check if we should switch to all-red
                elapsed_transition = current_time - (self.transition_end_time - self.p.yellow_time - self.p.all_red_time)
                if elapsed_transition >= self.p.yellow_time:
                    # Switch to all-red
                    all_red = 'r' * len(self.green_phases[0].state_string)
                    traci.trafficlight.setRedYellowGreenState(self.tls_id, all_red)
            return
        
        # ── Track green elapsed ──
        current_gp.green_elapsed = current_time - self.phase_start_time
        
        # ── COMPONENT 3: Urgency check ──
        if (current_gp.green_elapsed >= self.p.g_min and 
            self._check_urgency(current_time)):
            self.urgency_triggers += 1
            self._advance_to_next_phase()
            return
        
        # ── Normal phase end: switch when green duration expires ──
        if current_gp.green_elapsed >= current_gp.green_duration:
            self._advance_to_next_phase()
    
    def get_stats(self) -> dict:
        """Return summary statistics for logging."""
        return {
            "final_cycle_length": self.cycle_length,
            "urgency_triggers": self.urgency_triggers,
            "cycle_lengths_history": self.cycle_lengths_log,
            "num_cycle_recalculations": len(self.cycle_lengths_log) - 1,
        }


# ══════════════════════════════════════════════════════════════════════════
# MAIN SIMULATION RUNNER
# ══════════════════════════════════════════════════════════════════════════
def run_dwqp(seed: int = 42, use_gui: bool = False, enable_urgency: bool = True):
    """Run DWQP-ASC simulation and collect metrics."""
    
    sumo_bin = "sumo-gui" if use_gui else "sumo"
    tripinfo_file = os.path.join(OUTPUT, f"tripinfo_dwqp_s{seed}.xml")
    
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
    
    print(f"\n{'='*60}")
    print(f"  DWQP-ASC Simulation (seed={seed}, urgency={'ON' if enable_urgency else 'OFF'})")
    print(f"{'='*60}")
    
    traci.start(cmd)
    
    tls_ids = traci.trafficlight.getIDList()
    if not tls_ids:
        print("✗ No traffic lights found!")
        traci.close()
        return
    
    # ── Initialize DWQP-ASC controller ──
    params = DWQPParams(enable_urgency=enable_urgency)
    controller = DWQPController(tls_ids[0], params)
    
    # ── Data collection ──
    step_data = {
        "time": [],
        "total_halted": [],
        "total_vehicles": [],
    }
    all_lanes = controller.all_incoming_lanes
    
    # ── Simulation loop ──
    step = 0
    while step < SIM_END:
        traci.simulationStep()
        controller.step()
        step += 1
        
        # Collect data
        total_veh = 0
        total_halted = 0
        for lane in all_lanes:
            try:
                total_veh += traci.lane.getLastStepVehicleNumber(lane)
                total_halted += traci.lane.getLastStepHaltingNumber(lane)
            except traci.TraCIException:
                pass
        
        step_data["time"].append(step)
        step_data["total_halted"].append(total_halted)
        step_data["total_vehicles"].append(total_veh)
        
        if step % 600 == 0:
            stats = controller.get_stats()
            print(f"  t={step:>4}s | halted={total_halted:>3} | "
                  f"cycle={controller.cycle_length:.0f}s | "
                  f"urgency_triggers={stats['urgency_triggers']}")
    
    total_arrived = traci.simulation.getArrivedNumber()
    total_departed = traci.simulation.getDepartedNumber()
    traci.close()
    
    # ── Parse results ──
    delays = []
    try:
        tree = ET.parse(tripinfo_file)
        for trip in tree.getroot().findall("tripinfo"):
            delays.append(float(trip.get("timeLoss", 0)))
    except Exception:
        pass
    
    stats = controller.get_stats()
    
    # ── Print results ──
    avg_delay = sum(delays) / len(delays) if delays else 0
    avg_queue = sum(step_data["total_halted"]) / len(step_data["total_halted"])
    
    print(f"\n{'='*60}")
    print(f"  DWQP-ASC RESULTS (seed={seed})")
    print(f"{'='*60}")
    print(f"  Vehicles completed:     {len(delays)}")
    print(f"  Avg delay:              {avg_delay:.1f} s/veh")
    print(f"  Max delay:              {max(delays):.1f} s" if delays else "  Max delay: N/A")
    print(f"  Throughput:             {total_arrived/(SIM_END/3600):.0f} veh/hr")
    print(f"  Avg queue:              {avg_queue:.1f} veh")
    print(f"  Urgency triggers:       {stats['urgency_triggers']}")
    print(f"  Cycle recalculations:   {stats['num_cycle_recalculations']}")
    print(f"  Final cycle length:     {stats['final_cycle_length']:.1f}s")
    print(f"{'='*60}")
    
    # ── Save CSV ──
    import csv
    out_file = os.path.join(OUTPUT, f"results_dwqp_s{seed}.csv")
    with open(out_file, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["metric", "value"])
        w.writerow(["avg_delay", f"{avg_delay:.2f}"])
        w.writerow(["max_delay", f"{max(delays):.2f}" if delays else "N/A"])
        w.writerow(["throughput_vph", f"{total_arrived/(SIM_END/3600):.0f}"])
        w.writerow(["avg_queue", f"{avg_queue:.2f}"])
        w.writerow(["urgency_triggers", stats["urgency_triggers"]])
        w.writerow(["final_cycle_length", f"{stats['final_cycle_length']:.1f}"])
    print(f"  Saved → {out_file}")
    
    return avg_delay, avg_queue, total_arrived


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run DWQP-ASC adaptive signal control")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--no-urgency", action="store_true", help="Disable Component 3 for ablation")
    args = parser.parse_args()
    
    run_dwqp(seed=args.seed, use_gui=args.gui, enable_urgency=not args.no_urgency)
