#!/bin/bash
# Generate vehicle demand (trips) for the Ottawa intersection
# Run from the demand/ directory

NET="../network/ottawa.net.xml"
OUTPUT="ottawa_trips.rou.xml"

if [ ! -f "$NET" ]; then
    echo "✗ Network file not found at $NET"
    echo "  Run network/build_network.sh first."
    exit 1
fi

# Find randomTrips.py — location varies by SUMO installation
RANDOM_TRIPS=""
if [ -n "$SUMO_HOME" ]; then
    RANDOM_TRIPS="$SUMO_HOME/tools/randomTrips.py"
fi
if [ ! -f "$RANDOM_TRIPS" ]; then
    RANDOM_TRIPS=$(which randomTrips.py 2>/dev/null)
fi
if [ -z "$RANDOM_TRIPS" ]; then
    echo "✗ Cannot find randomTrips.py"
    echo "  Make sure SUMO_HOME is set: export SUMO_HOME=/path/to/sumo"
    exit 1
fi

echo "Using randomTrips.py at: $RANDOM_TRIPS"
echo ""

# ── Peak demand: ~800 veh/hr (departure every 4.5s) for first 1800s ──
echo "Generating peak demand (0-1800s, ~800 veh/hr)..."
python3 "$RANDOM_TRIPS" \
    -n "$NET" \
    -o "peak_trips.xml" \
    -b 0 -e 1800 \
    -p 4.5 \
    --route-file "peak_routes.rou.xml" \
    --validate \
    --seed 42

# ── Off-peak demand: ~400 veh/hr (departure every 9s) for 1800-3600s ──
echo "Generating off-peak demand (1800-3600s, ~400 veh/hr)..."
python3 "$RANDOM_TRIPS" \
    -n "$NET" \
    -o "offpeak_trips.xml" \
    -b 1800 -e 3600 \
    -p 9.0 \
    --route-file "offpeak_routes.rou.xml" \
    --validate \
    --seed 43

# ── Combine into single route file ──
echo "Combining into $OUTPUT ..."
python3 -c "
import xml.etree.ElementTree as ET
import sys

combined = ET.Element('routes')

for f in ['peak_routes.rou.xml', 'offpeak_routes.rou.xml']:
    try:
        tree = ET.parse(f)
        for child in tree.getroot():
            combined.append(child)
    except Exception as e:
        print(f'Warning: Could not parse {f}: {e}')

# Sort by depart time
vehicles = combined.findall('vehicle')
vehicles.sort(key=lambda v: float(v.get('depart', 0)))
combined_sorted = ET.Element('routes')
for v in vehicles:
    combined_sorted.append(v)

tree = ET.ElementTree(combined_sorted)
ET.indent(tree, space='  ')
tree.write('$OUTPUT', xml_declaration=True, encoding='UTF-8')
print(f'✓ Combined route file: $OUTPUT ({len(vehicles)} vehicles)')
"

echo ""
echo "DONE. Generated ~800 veh/hr peak + ~400 veh/hr off-peak over 3600s."
echo "Next: run  sumo-gui ../config/ottawa.sumocfg  to test visually."
