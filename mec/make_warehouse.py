#!/usr/bin/env python3
# RoboMaitri warehouse scenario for the ETSI MEC sandbox.
# Built from robomaitri-opt-b.yaml (IPEs already point at MN-A / MN-B).
#   keeps zone1/mep1 (-> MN-A) and zone2/mep2 (-> MN-B), drops zone3/zone4
#   one PoA per zone, coverage edges = zone boundary +- hysteresis
#   two UEs: robot1, robot2 (no demo paths)
# usage: python3 make_warehouse.py SRC DST LAT0 LON0
import copy, math, sys, uuid, yaml

# metres per degree on the WGS84 ellipsoid (PostGIS geography uses it)
def m_lat(p):
    p = math.radians(p); return 111132.92 - 559.82*math.cos(2*p) + 1.175*math.cos(4*p)
def m_lon(p):
    p = math.radians(p); return 111412.84*math.cos(p) - 93.5*math.cos(3*p)

SRC, DST = sys.argv[1], sys.argv[2]
LAT0, LON0 = float(sys.argv[3]), float(sys.argv[4])  # = Gazebo (0,0)

# Gazebo metres (x, y), same values as zones.yaml.
# The sandbox keeps a UE on its PoA until it leaves that PoA's coverage, so each
# PoA is a large-radius "sector" whose coverage edge is (almost) a straight line:
#   zone A coverage ends at y = BOUNDARY - HYST  -> A->B handover at y = -4.2
#   zone B coverage ends at y = BOUNDARY + HYST  -> B->A handover at y = -3.4
# Edge curvature across the warehouse (|x| <= 6.5 m) is < 0.36 m with R = 60 m.
BOUNDARY, HYST, RADIUS = -3.8, 0.4, 60.0
POA = {"zone1": ("poa-zoneA", (0.0, BOUNDARY - HYST + RADIUS)),
       "zone2": ("poa-zoneB", (0.0, BOUNDARY + HYST - RADIUS))}
ROBOT = {"zone1": ("robot1", (0.0, 0.0)), "zone2": ("robot2", (0.0, -5.0))}

def geo(x, y):
    lat = LAT0 + y / m_lat(LAT0)
    lon = LON0 + x / m_lon(LAT0)
    return [round(lon, 7), round(lat, 7)]

d = yaml.safe_load(open(SRC))
dom = next(x for x in d["deployment"]["domains"] if x.get("type") == "OPERATOR-CELLULAR")
dom["zones"] = [z for z in dom["zones"] if z["name"] not in ("zone3", "zone4")]

spare_ue = None
for z in dom["zones"]:
    for nl in z.get("networkLocations", []):
        for pl in nl.get("physicalLocations", []) or []:
            if pl.get("type") == "UE" and spare_ue is None:
                spare_ue = copy.deepcopy(pl)

for z in dom["zones"]:
    if z["name"] not in POA:
        continue
    nls = z.get("networkLocations", [])
    default = [nl for nl in nls if nl.get("type") == "DEFAULT"]
    poas = [nl for nl in nls if str(nl.get("type", "")).startswith("POA")]
    keep = next((p for p in poas if p.get("type") == "POA-5G"), poas[0])
    pname, (px, py) = POA[z["name"]]
    keep["name"] = pname
    keep.setdefault("geoData", {})
    keep["geoData"]["location"] = {"type": "Point", "coordinates": geo(px, py)}
    keep["geoData"]["radius"] = RADIUS
    ues = [pl for pl in keep.get("physicalLocations", []) or [] if pl.get("type") == "UE"]
    ue = ues[0] if ues else copy.deepcopy(spare_ue)
    rname, (rx, ry) = ROBOT[z["name"]]
    ue["name"] = rname
    if not ues:
        ue["id"] = str(uuid.uuid4())
    ue.setdefault("geoData", {})
    ue["geoData"]["location"] = {"type": "Point", "coordinates": geo(rx, ry)}
    ue["geoData"]["path"] = None
    ue["geoData"]["velocity"] = None
    ue["geoData"]["eopMode"] = None
    keep["physicalLocations"] = [ue]
    z["networkLocations"] = default + [keep]

d["name"] = DST.rsplit("/", 1)[-1].rsplit(".", 1)[0]
yaml.safe_dump(d, open(DST, "w"), sort_keys=False)

for z in dom["zones"]:
    print("ZONE", z["name"])
    for nl in z.get("networkLocations", []):
        loc = (nl.get("geoData") or {}).get("location")
        print("   ", nl.get("type"), nl["name"], loc["coordinates"] if loc else "")
        for pl in nl.get("physicalLocations", []) or []:
            l = (pl.get("geoData") or {}).get("location")
            print("       ", pl.get("type"), pl["name"], l["coordinates"] if l else "")
