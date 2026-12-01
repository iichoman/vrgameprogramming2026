"""Compute Camry v5a assembly shell/solid masses in kg. Python standard library.

Usage: python audit_rear_seat_mass.py camry-detailed-v5a.key SPLIT_OBJ_FOLDER
SPLIT_OBJ_FOLDER is the directory produced by extract_rear_seat.py.
Use --vehicle-objs FULL_OBJ_FOLDER (and optionally --process-manifest PATH)
to include front seats, both fixed panes, the wheels and complete door modules.
This audits masses of the represented shell and solid geometry. Discrete,
beam and point-mass elements are outside this geometry inventory.
"""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path


def cards(source):
    parts, sections, densities = {}, {}, {}
    state, index, sid = "", 0, None
    units = False
    with source.open(encoding="utf-8") as stream:
        for line in stream:
            if line.startswith("$"):
                units |= "model units: tons,mm,n,sec" in " ".join(line.lower().split())
                continue
            if line.startswith("*"):
                state, index = line.strip(), 0
                if state.startswith("*ELEMENT_"):
                    break
                continue
            if not line.strip():
                continue
            # LS-DYNA fields are fixed-width; a density can touch its material ID.
            if state == "*PART" and index == 1:
                parts[int(line[:10])] = (int(line[10:20]), int(line[20:30]))
            elif state in ("*SECTION_SOLID", "*SECTION_SHELL") and index == 0:
                sid = int(line[:10])
                sections[sid] = (state, ())
            elif state == "*SECTION_SHELL" and index == 1:
                sections[sid] = (state, tuple(float(line[i:i+10]) for i in (0,10,20,30) if line[i:i+10].strip()))
            elif state in ("*MAT_PIECEWISE_LINEAR_PLASTICITY", "*MAT_MODIFIED_PIECEWISE_LINEAR_PLASTICITY",
                           "*MAT_LOW_DENSITY_FOAM","*MAT_RIGID","*MAT_ELASTIC") and index == 0:
                densities[int(line[:10])] = float(line[10:20]) * 1e12  # tonne/mm³ -> kg/m³
            index += 1
    if not units:
        raise ValueError("Expected the Camry v5a tonne/mm/N/second unit declaration")
    return parts, sections, densities


def measure(material_cards, folder, groups, meshes):
    parts, sections, densities = material_cards
    represented = {pid for ids in groups.values() for pid in ids}
    volume = defaultdict(float)
    for mesh in meshes:
        if not represented.intersection(mesh["part_ids"]):
            continue
        vertices = []
        with (folder/mesh["filename"]).open(encoding="ascii") as stream:
            for line in stream:
                if line.startswith("v "):
                    vertices.append(tuple(map(float, line.split()[1:])))
                elif line.startswith("o "):
                    pid = int(line.split("_")[0][3:])
                    if pid not in represented:
                        continue
                    section, mid = parts[pid]
                    kind, thickness = sections[section]
                    if kind == "*SECTION_SHELL" and len(set(thickness)) != 1:
                        raise ValueError(f"Part {pid} has non-uniform shell thickness")
                elif line.startswith("f ") and pid in represented:
                    points = [vertices[int(k)-1] for k in line.split()[1:]]
                    a = points[0]
                    for b, c in zip(points[1:-1], points[2:]):
                        u = tuple(x-y for x,y in zip(b,a))
                        v = tuple(x-y for x,y in zip(c,a))
                        n = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
                        if kind == "*SECTION_SHELL":
                            volume[pid] += .5*math.hypot(*n)*thickness[0]*.001
                        else:
                            # The source extractor exports the outward-facing,
                            # closed boundary of each solid part.
                            volume[pid] += sum(x*y for x,y in zip(a,n))/6
    masses = {}
    for group, ids in groups.items():
        if any(volume[pid] <= 0 or densities[parts[pid][1]] <= 0 for pid in ids):
            raise ValueError(f"Missing or invalid volume/density in {group}")
        masses[group] = round(sum(volume[pid]*densities[parts[pid][1]] for pid in ids),4)
    return masses


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key", type=Path)
    parser.add_argument("split_objs", type=Path)
    parser.add_argument("--vehicle-objs", type=Path)
    parser.add_argument("--process-manifest", type=Path,
                        default=Path(__file__).with_name("process_vehicle_manifest.json"))
    args=parser.parse_args()
    material_cards=cards(args.key)
    split=json.loads((args.split_objs/"rear_seat.json").read_text(encoding="utf-8"))
    result=measure(material_cards, args.split_objs, split["groups"],split["meshes"])
    if args.vehicle_objs:
        vehicle=json.loads((args.vehicle_objs/"manifest.json").read_text(encoding="utf-8"))
        process=json.loads(args.process_manifest.read_text(encoding="utf-8"))
        ids=("Seat_Front_L","Seat_Front_R","Windshield","RearGlass",
             "Door_FL","Door_FR","Door_RL","Door_RR","Wheel_FL","Wheel_FR","Wheel_RL","Wheel_RR")
        groups={m["id"]:m["part_ids"] for m in process["modules"] if m["id"] in ids}
        if set(groups)!=set(ids):
            raise ValueError("Missing assembly modules in vehicle process manifest")
        result.update(measure(material_cards,args.vehicle_objs,groups,vehicle["meshes"]))
    print(json.dumps(result, indent=2))
