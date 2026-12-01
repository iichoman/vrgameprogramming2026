"""Recover the eight Camry seat-foot/floor inspection points.

Usage: python audit_front_rail_datums.py camry-detailed-v5a.key process_vehicle_manifest.json
Positions are Unreal asset/seat-local cm. The node-set centres measure alignment.
"""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path


FLOOR_AND_FOOT = {
    "L": {2100698:(2000109,2000806), 2100699:(2000108,2000805),
          2100700:(2000108,2000828), 2100701:(2000109,2000829)},
    "R": {2100702:(2000154,2000848), 2100703:(2000153,2000849),
          2100704:(2000153,2000846), 2100781:(2000154,2000847)},
}


def cards(path):
    with path.open(encoding="ascii", errors="replace") as stream:
        for line in stream:
            if line.startswith("*"):
                kind, first = line.strip(), True
            elif line.strip() and not line.startswith("$"):
                yield kind, first, line
                first = False


def measure(key, manifest):
    expected = set(FLOOR_AND_FOOT["L"]) | set(FLOOR_AND_FOOT["R"])
    groups, node_sets = {}, defaultdict(set)
    for kind, first, line in cards(key):
        if kind == "*SET_NODE_LIST":
            if first:
                group = int(line[:10])
            else:
                node_sets[group].update(int(x) for x in line.split() if int(x))
        elif kind == "*CONSTRAINED_NODAL_RIGID_BODY" and int(line[:10]) in expected:
            groups[int(line[:10])] = int(line[20:30])
    if set(groups) != expected:
        raise ValueError("Missing Camry foot-to-floor rigid set")
    needed = set().union(*(node_sets[g] for g in groups.values()))
    coord, owners = {}, defaultdict(set)
    for kind, _, line in cards(key):
        if kind == "*NODE" and int(line[:8]) in needed:
            coord[int(line[:8])] = tuple(float(line[k:k+16])*s for k,s in zip((8,24,40),(.1,-.1,.1)))
        elif kind in ("*ELEMENT_SHELL","*ELEMENT_SOLID","*ELEMENT_BEAM","*ELEMENT_DISCRETE"):
            fields = line[16:32] if kind in ("*ELEMENT_BEAM","*ELEMENT_DISCRETE") else line[16:]
            for node in needed.intersection(map(int,fields.split())):
                owners[node].add(int(line[8:16]))
    entries = json.loads(manifest.read_text(encoding="utf8"))["meshes"]
    result = {}
    for side, specs in FLOOR_AND_FOOT.items():
        meshes = [m["bounds_m"] for m in entries if m["category"] == "Seat_Front_"+side]
        center = [(min(box[0][k] for box in meshes)+max(box[1][k] for box in meshes))*s
                  for k,s in enumerate((50.,-50.,50.))]
        points = {}
        for rid, pair in specs.items():
            members = node_sets[groups[rid]]
            if set().union(*(owners[n] for n in members)) != set(pair):
                raise ValueError(f"Rigid set {rid} no longer ties the expected floor and foot")
            cad = [sum(coord[n][i] for n in members)/len(members) for i in range(3)]
            points[rid] = {"node_set":groups[rid], "nodes":len(members), "floor_foot_pids":pair,
                           "cad_ue_cm":cad, "seat_local_cm":[p-c for p,c in zip(cad,center)]}
        local = [p["seat_local_cm"] for p in points.values()]
        spans = [max(p[i] for p in local)-min(p[i] for p in local) for i in (0,1)]
        yaw_mm = 20.*math.sin(math.radians(.9)/2)*max(math.hypot(p[0],p[1]) for p in local)
        if spans[0] < 40. or spans[1] < 35. or yaw_mm <= 5.:
            raise ValueError(f"Foot spacing or rotation negative control failed on {side}")
        result[side] = {"feet":points, "span_xy_cm":spans, "yaw_0.9deg_worst_mm":yaw_mm}
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    print(json.dumps(measure(args.key,args.manifest),indent=2))
