#!/usr/bin/env python3
# Make robomaitri-opt-b.yaml from dep-opt-b.yaml:
# point every MEC-IPE at the RoboMaitri ACME MN-CSEs on the host PC.
import re, sys, yaml

SRC, DST, HOST = sys.argv[1], sys.argv[2], sys.argv[3]
# mep -> (port, cse-id, cse-name)
CSE = {
    "mep1": ("8081", "id-mn-a", "cse-mn-a"),
    "mep2": ("8082", "id-mn-b", "cse-mn-b"),
    "mep3": ("8081", "id-mn-a", "cse-mn-a"),
    "mep4": ("8082", "id-mn-b", "cse-mn-b"),
}

def fix_env(env, mep):
    port, cid, cname = CSE[mep]
    new = {
        "MEEP_CSE_URL": f"http://{HOST}",
        "MEEP_CSE_PORT": port,
        "MEEP_CSE_ID": cid,
        "MEEP_CSE_NAME": cname,
        "MEEP_CSE_USER": "",
        "MEEP_CSE_PASSWORD": "",
    }
    def one(item):
        k = item.split("=", 1)[0].strip()
        return f"{k}={new[k]}" if k in new else item
    if isinstance(env, str):
        return ",".join(one(i) for i in env.split(","))
    if isinstance(env, list):
        return [one(i) if isinstance(i, str) else i for i in env]
    return env

changed = []
def walk(o):
    if isinstance(o, dict):
        name = str(o.get("name", ""))
        if "meep-ipe" in name and "environment" in o:
            m = re.search(r"mep\d", name)
            if m and m.group(0) in CSE:
                o["environment"] = fix_env(o["environment"], m.group(0))
                changed.append(f"{name} -> {CSE[m.group(0)][2]}")
        for v in o.values():
            walk(v)
    elif isinstance(o, list):
        for v in o:
            walk(v)

d = yaml.safe_load(open(SRC))
walk(d)
d["name"] = DST.rsplit("/", 1)[-1].rsplit(".", 1)[0]
yaml.safe_dump(d, open(DST, "w"), sort_keys=False)
print("changed:", *changed, sep="\n  ")
if not changed:
    print("WARNING: no meep-ipe process found - send me: grep -n -A3 'meep-ipe' " + SRC)
