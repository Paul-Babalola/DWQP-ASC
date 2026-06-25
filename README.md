# DWQP-ASC: Delay-Weighted Queue-Pressure Adaptive Signal Control
## Group 13 — CSI5195 — University of Ottawa

---

## Project Structure

```
dwqp-asc/
├── README.md              ← You are here
├── network/
│   ├── get_network.sh     ← Downloads Ottawa intersection from OSM
│   └── build_network.sh   ← Converts OSM → SUMO .net.xml
├── demand/
│   └── generate_demand.sh ← Creates vehicle trips
├── config/
│   ├── ottawa.sumocfg     ← Main SUMO configuration
│   └── detectors.add.xml  ← Induction loop sensor definitions
├── scripts/
│   ├── 01_verify_traci.py ← Phase 2: TraCI hello world
│   ├── 02_baseline_run.py ← Phase 2: Run baseline + collect data
│   ├── 03_dwqp_asc.py     ← Phase 3-5: Full DWQP-ASC algorithm
│   └── 04_experiment.py   ← Phase 6: Run all scenarios × 10 seeds
└── output/                ← Simulation results go here
```

---

## PHASE 1: Build the Network (No Python needed)

### Step 1.1 — Pick your Ottawa intersection

Open Google Maps and find a 4-leg signalized intersection. Good candidates:
- **Baseline Rd & Merivale Rd** (45.3378, -75.7134) — classic suburban 4-way
- **Bank St & Riverside Dr** (45.3934, -75.6718) — high traffic
- **Carling Ave & Bronson Ave** (45.3952, -75.7087) — busy arterial

### Step 1.2 — Download the OSM data

**Option A: Using the script (Linux/Mac)**
```bash
cd network/
bash get_network.sh
```

**Option B: Manual download**
1. Go to https://www.openstreetmap.org/export
2. Navigate to your intersection
3. Click "Manually select a different area"
4. Draw a box ~300m around the intersection
5. Click "Export" → save as `network/ottawa_intersection.osm`

### Step 1.3 — Convert to SUMO network
```bash
cd network/
bash build_network.sh
```
This runs `netconvert` and produces `ottawa.net.xml`.

### Step 1.4 — Clean up in netedit
```bash
netedit network/ottawa.net.xml
```
Check:
- Lane counts match reality (Google Street View)
- Turn lanes are correct
- Traffic light phases look reasonable (right-click TLS → "Edit")
- Save when done

### Step 1.5 — Generate demand
```bash
cd demand/
bash generate_demand.sh
```

### Step 1.6 — Visual test run
```bash
sumo-gui config/ottawa.sumocfg
```
Click the green "Play" button. Watch vehicles flow. If they crash or deadlock, go back to netedit.

---

## PHASE 2: Python + TraCI

### Step 2.1 — Verify TraCI connection
```bash
python scripts/01_verify_traci.py
```
This connects Python to SUMO, steps 100 timesteps, prints detector data, then closes.

### Step 2.2 — Run baseline and collect data
```bash
python scripts/02_baseline_run.py
```
Runs the full 3600s simulation with fixed-time signals, saves metrics to `output/`.

---

## PHASE 3-5: DWQP-ASC Implementation
```bash
python scripts/03_dwqp_asc.py
```

## PHASE 6: Full Experiment
```bash
python scripts/04_experiment.py
```
Runs all 4 scenarios × 10 seeds, produces comparison plots.
