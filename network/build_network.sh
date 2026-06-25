#!/bin/bash
# Convert OSM data to SUMO network
# Run from the network/ directory

INPUT="ottawa_intersection.osm"
OUTPUT="ottawa.net.xml"

if [ ! -f "$INPUT" ]; then
    echo "✗ $INPUT not found. Run get_network.sh first."
    exit 1
fi

echo "Converting $INPUT → $OUTPUT ..."

netconvert \
    --osm-files "$INPUT" \
    --output-file "$OUTPUT" \
    --geometry.remove \
    --roundabouts.guess \
    --ramps.guess \
    --junctions.join \
    --tls.guess-signals true \
    --tls.default-type actuated \
    --tls.join \
    --edges.join \
    --no-turnarounds true \
    --offset.disable-normalization true

if [ -f "$OUTPUT" ]; then
    echo "✓ Network created: $OUTPUT"
    echo ""
    echo "NEXT STEPS:"
    echo "  1. Open in netedit to verify:  netedit $OUTPUT"
    echo "  2. Check lane counts match Google Street View"
    echo "  3. Verify traffic light phases (right-click TLS)"
    echo "  4. Save when satisfied"
else
    echo "✗ netconvert failed. Check error messages above."
    echo ""
    echo "FALLBACK: Create a synthetic intersection instead:"
    echo "  netgenerate --grid --grid.number 1 --grid.length 200 \\"
    echo "    --default.lanenumber 2 --output-file $OUTPUT \\"
    echo "    --turn-lanes 1 --tls.guess true"
fi
