#!/bin/bash
# Download OSM data for an Ottawa intersection
# Default: Baseline Rd & Merivale Rd (good 4-leg signalized intersection)
#
# To use a different intersection, change the coordinates below.
# The bbox format is: left,bottom,right,top (lon_min,lat_min,lon_max,lat_max)
# Use ~0.003 degrees padding around the intersection center (~300m)

# Intersection center: Baseline Rd & Merivale Rd
LAT=45.3378
LON=-75.7134
PAD=0.003

BOTTOM=$(echo "$LAT - $PAD" | bc)
TOP=$(echo "$LAT + $PAD" | bc)
LEFT=$(echo "$LON - $PAD" | bc)
RIGHT=$(echo "$LON + $PAD" | bc)

echo "Downloading OSM data for bbox: $LEFT,$BOTTOM,$RIGHT,$TOP"

curl -o ottawa_intersection.osm \
  "https://api.openstreetmap.org/api/0.6/map?bbox=$LEFT,$BOTTOM,$RIGHT,$TOP"

if [ -f ottawa_intersection.osm ]; then
    echo "✓ Downloaded ottawa_intersection.osm"
    echo "  Size: $(wc -c < ottawa_intersection.osm) bytes"
else
    echo "✗ Download failed. Try the manual method:"
    echo "  1. Go to https://www.openstreetmap.org/export"
    echo "  2. Navigate to $LAT, $LON"
    echo "  3. Export and save as network/ottawa_intersection.osm"
fi
