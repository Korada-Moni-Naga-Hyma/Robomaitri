import re, sys
src, dst, host = sys.argv[1], sys.argv[2], sys.argv[3]
CSE = {"mep1": ("8081", "id-mn-a", "cse-mn-a"), "mep2": ("8082", "id-mn-b", "cse-mn-b"),
       "mep3": ("8081", "id-mn-a", "cse-mn-a"), "mep4": ("8082", "id-mn-b", "cse-mn-b")}
lines = open(src).read().split("\n")
n = 0
for i, l in enumerate(lines):
    if "MEEP_CSE_URL=" not in l:
        continue
    n += 1
    m = re.search(r'MEEP_LOCATION_NAME="?(mep\d)', l)
    mep = m.group(1) if m else None
    j = i
    while mep is None and j > max(0, i - 80):
        j -= 1
        mm = re.search(r'\b(mep[1-4])\b', lines[j])
        if mm:
            mep = mm.group(1)
    mep = mep or f"mep{n}"
    port, cid, cname = CSE[mep]
    val = {"MEEP_CSE_URL": f"http://{host}", "MEEP_CSE_PORT": port, "MEEP_CSE_ID": cid,
           "MEEP_CSE_NAME": cname, "MEEP_CSE_USER": "", "MEEP_CSE_PASSWORD": ""}
    for k, v in val.items():
        l = re.sub(rf'{k}="[^"]*"', f'{k}="{v}"', l)
    lines[i] = l
    print(f"line {i+1}: {mep} -> {cname}:{port}")
open(dst, "w").write("\n".join(lines))
print("done, replaced", n)
