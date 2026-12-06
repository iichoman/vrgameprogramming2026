"""Check a measured rear-seat pose against the original installed rear parts.

python audit_rear_seat_pocket.py CAMRY_KEY --pose 0 0 0 0 0 0 --pose 0 0 .2 0 0 0
Units are UE centimetres and degrees about the source part's bounding-box centre.
These discrete FE surface checks do not certify a swept robot or vehicle route.
"""
import argparse
import json
from pathlib import Path
from collections import Counter, defaultdict

import numpy as np
from audit_rear_seat_entry import TriangleTree, candidate_pairs, sat
from camry_geometry import make_surfaces
from extract_rear_seat import GROUPS


def rear_surfaces(key):
    selected = {pid for parts in GROUPS.values() for pid in parts}
    shells, solids, points = defaultdict(list), defaultdict(list), {}
    section = ""
    # The reviewed Camry v5a KEY lists elements before nodes.
    with key.open(encoding="utf8") as source:
        for line in source:
            if line.startswith("*"):
                section = line.strip()
            elif line.startswith("$") or not line.strip():
                continue
            elif section in ("*ELEMENT_SHELL", "*ELEMENT_SOLID"):
                pid = int(line[8:16])
                if pid in selected:
                    ids = list(map(int, line[16:].split()))
                    (shells if section == "*ELEMENT_SHELL" else solids)[pid].extend(ids)
                    points.update(dict.fromkeys(ids))
            elif section == "*NODE":
                nid = int(line[:8])
                if nid in points:
                    points[nid] = tuple(float(line[i:i+16]) for i in (8, 24, 40))
    if selected != shells.keys() | solids.keys() or not all(points.values()):
        raise ValueError("Expected the complete Camry v5a rear-seat parts and nodes")
    offsets, coordinates = {}, []
    for nid, point in points.items():
        offsets[nid] = len(coordinates)
        coordinates.extend(point)
    surfaces, _, _, _ = make_surfaces(shells, solids, offsets, coordinates)
    result = {}
    for pid, surface in surfaces.items():
        faces = np.asarray(surface).reshape(-1, 4)
        indices = np.concatenate((faces[:, :3], faces[faces[:, 3] != 0][:, [0, 2, 3]]))
        result[pid] = np.array([[points[n] for n in face] for face in indices]) * [.1, -.1, .1]
    return result


def audit(key, part, installed, poses):
    surfaces = rear_surfaces(key)
    def group(names):
        pids = [pid for name in names for pid in GROUPS[name]]
        return np.concatenate([surfaces[p] for p in pids]), np.repeat(pids, [len(surfaces[p]) for p in pids])
    fixed, fixed_ids = group(installed)
    moving, moving_ids = group([part])
    fixed_tree = TriangleTree(fixed)
    pivot = (moving.min(axis=(0, 1)) + moving.max(axis=(0, 1))) / 2
    rows = []
    for pose in poses:
        angles = np.deg2rad(pose[3:])
        cx, cy, cz = np.cos(angles)
        sx, sy, sz = np.sin(angles)
        rotation = np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]]) @ np.array(
            [[cy,0,sy],[0,1,0],[-sy,0,cy]]) @ np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]])
        posed = (moving - pivot) @ rotation.T + pivot
        offset = np.asarray(pose[:3])
        a, b = candidate_pairs(fixed_tree, TriangleTree(posed), offset)
        hits = sat(fixed[a], posed[b] + offset)
        pairs = Counter(zip(fixed_ids[a[hits]].tolist(), moving_ids[b[hits]].tolist()))
        rows.append({"pose": pose, "intersecting_triangle_pairs": int(hits.sum()),
                     "fixed_moving_source_ids": {f"{k}/{m}": n for (k, m), n in pairs.items()}})
    return {"part": part, "installed_rear_geometry": installed, "cases": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key", type=Path)
    parser.add_argument("--part", choices=GROUPS, default="Seat_Rear_Cushion")
    parser.add_argument("--installed", choices=GROUPS, nargs="+")
    parser.add_argument("--pose", type=float, nargs=6, action="append", required=True)
    args = parser.parse_args()
    installed = args.installed or [p for p in GROUPS if p != args.part]
    if args.part in installed or len(set(installed)) != len(installed):
        parser.error("Installed pieces must be unique and exclude the moving part")
    print(json.dumps(audit(args.key, args.part, installed, args.pose), indent=2))
