"""Inventory Camry rear cushion shell stiffness, topology, and attachment data.

Usage: python audit_cushion_shell.py CAMRY_KEY
Source unit system is tonne, millimetre, newton, second. Plate stiffness here
is a local elastic constitutive quantity. This inventory does not identify a
force/displacement curve for lifting, deforming or releasing the assembly.
"""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import median


PIDS = {2000980, 2001010, 2001018}
DATUM_SETS = {2200101, 2200102}
FOAM_TIES = set(range(2100096, 2100101))


def audit(source):
    parts, sections, materials, faces, coords, sets = {}, {}, {}, defaultdict(list), {}, {}
    foam_nodes, ties = set(), {}
    element_kind = ""
    source_units = False
    with source.open(encoding="utf8") as stream:
        for line in stream:
            if line.startswith("$"):
                source_units |= "model units: tons,mm,n,sec" in " ".join(line.lower().split())
                continue
            if line.startswith("*"):
                element_kind, record = line.strip(), 0
                continue
            if not line.strip():
                continue
            if element_kind == "*PART":
                if record == 0:
                    title = line.strip()
                elif record == 1 and int(line[:10]) in PIDS:
                    pid, section, material = (int(line[i:i+10]) for i in (0, 10, 20))
                    parts[pid] = (title, section, material)
            elif element_kind == "*SECTION_SHELL":
                if record == 0:
                    section, formulation, integration_points = (int(line[i:i+10]) for i in (0, 10, 30))
                elif record == 1 and section in PIDS:
                    thickness = [float(line[i:i+10]) for i in (0, 10, 20, 30)]
                    if len(set(thickness)) != 1:
                        raise ValueError("Nonuniform section")
                    sections[section] = (formulation, integration_points, thickness[0])
            elif element_kind == "*MAT_PIECEWISE_LINEAR_PLASTICITY" and record == 0:
                material = int(line[:10])
                if material in PIDS:
                    materials[material] = [float(line[i:i+10]) for i in (10, 20, 30, 40)]
            elif element_kind == "*SET_NODE_LIST":
                if record == 0:
                    sid = int(line[:10])
                elif sid in DATUM_SETS or 2200096 <= sid <= 2200100:
                    sets.setdefault(sid, set()).update(n for n in map(int, line.split()) if n)
            elif element_kind == "*CONSTRAINED_NODAL_RIGID_BODY" and int(line[:10]) in FOAM_TIES:
                ties[int(line[:10])] = int(line[20:30])
            elif element_kind == "*ELEMENT_SOLID" and int(line[8:16]) == 2001015:
                ids = list(map(int, line[16:].split()))
                foam_nodes.update(ids)
                coords.update(dict.fromkeys(ids))
            elif element_kind == "*ELEMENT_SHELL":
                pid = int(line[8:16])
                if pid in PIDS:
                    face = list(dict.fromkeys(map(int, line[16:48].split())))
                    faces[pid].append(face)
                    coords.update(dict.fromkeys(face))
            elif element_kind == "*NODE":
                nid = int(line[:8])
                if nid in coords:
                    coords[nid] = tuple(float(line[i:i+16]) for i in (8, 24, 40))
            record += 1
    if not source_units or set(faces) != PIDS or set(sets) != DATUM_SETS | set(ties.values()) or set(ties) != FOAM_TIES:
        raise ValueError("Source geometry, datums or declared units changed")
    base_nodes = {n for face in faces[2000980] for n in face}
    foam_connections = []
    for tie, sid in sorted(ties.items()):
        nodes = sets[sid]
        if not nodes.issubset(base_nodes | foam_nodes):
            raise ValueError(f"Unexpected ownership for connection {tie}")
        center = [sum(coords[n][i] for n in nodes)/len(nodes)*s for i,s in enumerate((.1,-.1,.1))]
        foam_connections.append({"rigid_body":tie, "node_set":sid, "base_nodes":len(nodes & base_nodes),
                                 "foam_nodes":len(nodes & foam_nodes), "ue_center_cm":center})
    result = {}
    for pid in sorted(PIDS):
        title, section, material = parts[pid]
        formulation, integration_points, h = sections[section]
        rho, E, nu, yield_mpa = materials[material]
        nodes = {n for face in faces[pid] for n in face}
        edge_counts = Counter(tuple(sorted((a, b))) for face in faces[pid] for a, b in zip(face, face[1:] + face[:1]))
        lengths = sorted(math.dist(coords[a], coords[b]) for a, b in edge_counts)
        xyz = [tuple(coords[n][i] for n in nodes) for i in range(3)]
        result[pid] = {"title": title, "shells": len(faces[pid]), "triangles": sum(len(f)==3 for f in faces[pid]),
                       "nodes": len(nodes), "shell_formulation": formulation,
                       "through_thickness_points": integration_points,
                       "span_xyz_mm": [max(v)-min(v) for v in xyz],
                       "edge_mm_min_median_max": [lengths[0], median(lengths), lengths[-1]],
                       "unshared_edges": sum(n==1 for n in edge_counts.values()),
                       "nodes_at_left_right_datum": [len(nodes & sets[n]) for n in sorted(DATUM_SETS)],
                       "thickness_mm": h, "density_kg_m3": rho*1.e12, "E_MPa": E,
                       "poisson": nu, "nominal_yield_MPa": yield_mpa,
                       "local_elastic_plate_D_N_mm": E*h**3/(12*(1-nu**2))}
    return {"parts": result, "base_to_foam_shared_nodes":len(base_nodes & foam_nodes),
            "base_to_foam_connections":foam_connections, "limits": [
        "D is the elastic isotropic plate constitutive coefficient. Geometry, support conditions and contact determine actual force.",
        "Two tied sets locate installed connections. They supply neither clip snap stroke nor a release-force curve.",
        "Test representative tools, upholstery, friction and single-side fixture compliance before interpreting actuator force."]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key", type=Path)
    print(json.dumps(audit(parser.parse_args().key), indent=2))
