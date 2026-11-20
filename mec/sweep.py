#!/usr/bin/env python3
# Move robot1 across the zone boundary in small steps (via the sandbox GIS API)
# and print where the MEC platform hands it over (read back via MEC 013 Location).
import json, math, ssl, sys, time, urllib.request

# metres per degree on the WGS84 ellipsoid (PostGIS geography uses it)
def m_lat(p):
    p = math.radians(p); return 111132.92 - 559.82*math.cos(2*p) + 1.175*math.cos(4*p)
def m_lon(p):
    p = math.radians(p); return 111412.84*math.cos(p) - 93.5*math.cos(3*p)

SBX = sys.argv[1] if len(sys.argv) > 1 else "sbx92o7zyp"
HOST = "https://10.97.0.248"
LAT0, LON0 = 17.5937, 78.1236
UE, X = "robot1", 0.0
CTX = ssl._create_unverified_context()

def call(method, url, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, context=CTX, timeout=10) as r:
        txt = r.read().decode()
        return json.loads(txt) if txt.strip() else {}

def move(x, y):
    lat = LAT0 + y / m_lat(LAT0)
    lon = LON0 + x / m_lon(LAT0)
    call("POST", f"{HOST}/{SBX}/gis/v1/geodata/{UE}",
         {"assetName": UE, "assetType": "UE", "subType": "UE",
          "location": {"type": "Point", "coordinates": [round(lon, 7), round(lat, 7)]}})

def where():
    r = call("GET", f"{HOST}/{SBX}/mep1/location/v3/queries/users?address={UE}")
    u = r["userList"]["user"][0]
    return u.get("zoneId"), u.get("accessPointId")

def sweep(y_from, y_to, step):
    n = int(round(abs(y_to - y_from) / step))
    s = step if y_to > y_from else -step
    last = where()
    print(f"start  y={y_from:+.1f}  {last}")
    for i in range(n + 1):
        y = round(y_from + i * s, 2)
        move(X, y)
        time.sleep(1.5)
        now = where()
        mark = "   <-- HANDOVER" if now != last else ""
        print(f"       y={y:+.1f}  {now[0]} {now[1]}{mark}")
        last = now

move(X, 1.0); time.sleep(2)
print("== zone A -> zone B")
sweep(-3.0, -4.8, 0.1)
print("== zone B -> zone A")
sweep(-4.8, -2.8, 0.1)
move(X, 1.0)
