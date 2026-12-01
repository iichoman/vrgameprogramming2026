"""Split the exported Camry rear seat by original LS-DYNA part ID.

Input is the directory containing the full-vehicle or process OBJ manifest.
Faces stay in the original vehicle axes and material groups. Naming of the
two last side airbag records is reversed relative to geometry: assigning
2001044/45 follows their measured mounting positions in vehicle coordinates.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import re


GROUPS = {
    "Seat_Rear_Cushion": (2000980, 2001015),
    "Seat_Rear_Back_L": (2001011, 2001014, 2001024),
    "Seat_Rear_Back_R": (2001012, 2001013, 2001025),
    "Seat_Rear_Bolster_L": (2001027, 2001028, 2001029, 2001030, 2001031, 2001045),
    "Seat_Rear_Bolster_R": (2000990, 2000992, 2000994, 2001004, 2001026, 2001044),
    "Seat_Rear_Fixtures": (2001000, 2001001, 2001002, 2001006, 2001007, 2001008,
                           2001009, 2001010, 2001016, 2001017, 2001018, 2001019,
                           2001020, 2001021, 2001022, 2001023, 2001032),
}


def extract(source, output):
    if sum(map(len,GROUPS.values()))!=37:
        raise ValueError("Rear-seat BOM contains a duplicate or missing part")
    write_groups(source,output,GROUPS,"RearSeat","rear_seat")


def write_groups(source,output,groups,category,manifest_name):
    inventory = json.loads((source / "manifest.json").read_text(encoding="utf-8"))
    assigned = {pid: group for group, ids in groups.items() for pid in ids}
    if len(assigned)!=sum(map(len,groups.values())):
        raise ValueError("Duplicate FE part assignment")
    counts = defaultdict(int)
    buckets = defaultdict(list)
    for mesh in inventory["meshes"]:
        keep = set(mesh["part_ids"]) & assigned.keys()
        if not keep:
            continue
        points, pid = [], None
        with (source / mesh["filename"]).open(encoding="utf-8") as stream:
            for line in stream:
                if line.startswith("v "):
                    points.append(tuple(map(float, line.split()[1:4])))
                elif line.startswith("o "):
                    pid = int(re.match(r"o p(\d+)_", line)[1])
                elif line.startswith("f ") and pid in keep:
                    face = tuple(points[int(i)-1] for i in line.split()[1:])
                    counts[pid] += len(face)-2
                    buckets[assigned[pid], mesh["material"]].append((pid, face))
    source_parts = {p["part_id"]: p for p in inventory["parts"] if p["part_id"] in assigned}
    for pid in assigned:
        if pid not in source_parts or counts[pid] != source_parts[pid]["triangles"] or not counts[pid]:
            raise ValueError(f"Triangle coverage mismatch for FE part {pid}")
    output.mkdir(parents=True, exist_ok=True)
    manifest = {"meshes": [], "groups": groups,
                "source_parts": {pid: source_parts[pid]["name"] for pid in assigned},
                "triangles": sum(counts.values())}
    for (group, material), faces in sorted(buckets.items()):
        name = f"SM_{group}_{material}"
        vertices = dict.fromkeys(p for _, face in faces for p in face)
        lookup = {p: i for i, p in enumerate(vertices, 1)}
        lo = [min(p[a] for p in vertices) for a in range(3)]
        hi = [max(p[a] for p in vertices) for a in range(3)]
        with (output / (name+".obj")).open("w", encoding="ascii", newline="\n") as out:
            out.write("# original vehicle coordinates in metres\n")
            for point in vertices:
                out.write("v " + " ".join(format(v, ".9g") for v in point) + "\n")
            previous = None
            for pid, face in faces:
                if pid != previous:
                    out.write(f"o p{pid}_{source_parts[pid]['name']}\n")
                    previous = pid
                out.write("f " + " ".join(str(lookup[p]) for p in face) + "\n")
        manifest["meshes"].append(dict(name=name, filename=name+".obj", category=category,
            group=group, material=material, bounds_m=[lo, hi],
            triangles=sum(len(f)-2 for _, f in faces), part_ids=sorted({pid for pid,_ in faces})))
    (output/(manifest_name+".json")).write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"{len(assigned)} FE parts, {len(buckets)} material meshes, {manifest['triangles']} triangles")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    extract(args.source, args.output)
