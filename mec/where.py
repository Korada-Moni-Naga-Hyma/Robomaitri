#!/usr/bin/env python3
# Print every sandbox asset in Gazebo metres (same conversion as the twin bridge).
import json, math, ssl, sys, urllib.request
SBX = sys.argv[1] if len(sys.argv) > 1 else "sbx92o7zyp"
LAT0, LON0 = 17.5937, 78.1236
p = math.radians(LAT0)
MLAT = 111132.92 - 559.82 * math.cos(2 * p) + 1.175 * math.cos(4 * p)
MLON = 111412.84 * math.cos(p) - 93.5 * math.cos(3 * p)
url = f"https://10.97.0.248/{SBX}/gis/v1/geodata"
data = json.load(urllib.request.urlopen(url, context=ssl._create_unverified_context()))
for a in data["geoDataAssets"]:
    lon, lat = a["location"]["coordinates"]
    name, radius = a["assetName"], a.get("radius", "-")
    print(f"{name:10s} x={(lon - LON0) * MLON:+7.2f} m  y={(lat - LAT0) * MLAT:+7.2f} m  radius={radius}")
