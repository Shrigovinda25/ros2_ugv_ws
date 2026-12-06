#!/bin/bash
# Run once while the Pi (or your laptop) has internet, so the dashboard map
# library works offline in the field. Map tiles themselves still need internet
# unless you add an offline tile server.
set -e
cd "$(dirname "$0")"
mkdir -p leaflet/images
base=https://unpkg.com/leaflet@1.9.4/dist
for f in leaflet.js leaflet.css images/layers.png images/layers-2x.png images/marker-icon.png images/marker-icon-2x.png images/marker-shadow.png; do
  curl -fsSL -o "leaflet/$f" "$base/$f"
done
echo "Leaflet saved to $(pwd)/leaflet — rebuild with colcon so it is installed."
