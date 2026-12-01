"""Audit the source FE ownership and nominal collision of the 8 front seat rail patches.
Run: python audit_front_seat_attachments.py CAMRY_KEY PROCESS_OBJ_DIR SPLIT_OBJ_DIR
Requires NumPy and audit_rear_seat_entry.py. Units of the geometric checks are cm.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
from audit_rear_seat_entry import TriangleTree, candidate_pairs, sat, triangles, united


def element_nodes(key, memberships):
    nodes=defaultdict(set)
    counts=defaultdict(int)
    shared=defaultdict(lambda:defaultdict(set))
    for mode in ("collect","compare"):
        state=""
        chosen=set().union(*nodes.values()) if nodes else set()
        with key.open(encoding="utf8") as stream:
            for row in stream:
                if row.startswith("*"):
                    state=row.strip()
                    continue
                if row.startswith("$") or not row.strip():
                    continue
                if state not in ("*ELEMENT_SHELL","*ELEMENT_SOLID","*ELEMENT_BEAM"):
                    continue
                pid=int(row[8:16])
                if mode=="collect":
                    if state=="*ELEMENT_SHELL" and pid in memberships:
                        counts[pid]+=1
                        nodes[pid].update(int(n) for n in row[16:].split())
                elif pid not in memberships:
                    # Connectivity fields are 8-character integer node IDs.
                    # A beam may have ancillary fields; only endpoints count.
                    data=row[16:32] if state=="*ELEMENT_BEAM" else row[16:]
                    overlap={int(n) for n in data.split()} & chosen
                    if overlap:
                        for part,source in nodes.items():
                            if source & overlap:
                                shared[part][pid].update(source & overlap)
    return {pid:{"shell_count":counts[pid],"node_count":len(nodes[pid]),
                  "neighbor_pids":{other:len(matches) for other,matches in shared[pid].items()}}
            for pid in sorted(memberships)}


def check(vehicle,split,key):
    entries=json.loads((vehicle/"manifest.json").read_text(encoding="utf8"))["meshes"]
    groups=json.loads((split/"front_seat_attachments.json").read_text(encoding="utf8"))["groups"]
    sides=("L","R")
    assignments={p:s for s in sides for p in groups["Seat_Front_Attachment_"+s]}
    ownership=element_nodes(key,assignments)
    for pid, record in ownership.items():
        seat_pids={p for e in entries if e["category"]=="Seat_Front_"+assignments[pid] for p in e["part_ids"]}
        if not record["neighbor_pids"] or not set(record["neighbor_pids"]).issubset(seat_pids):
            raise ValueError(f"Unexpected FE ownership for {pid}: {record}")
    nominal={}
    remainder,_=triangles(split/"SM_Body_InterfaceReview_Remainder_Dark.obj")
    body_tree=TriangleTree(remainder)
    for side in sides:
        seat,seat_ids=united(triangles(vehicle/e["filename"]) for e in entries if e["category"]=="Seat_Front_"+side)
        patches,_=triangles(split/("SM_Seat_Front_Attachment_"+side+"_Dark.obj"))
        # Only these interfaces are changing owner. Count coincident source
        # triangles as intentional duplicate node incidence at the tied patch.
        a,b=candidate_pairs(TriangleTree(seat),TriangleTree(patches),np.zeros(3))
        contact=sat(seat[a],patches[b])
        count=int(contact.sum())
        carried=np.concatenate((seat,patches))
        c,d=candidate_pairs(body_tree,TriangleTree(carried),np.zeros(3))
        remaining_hits=int(sat(remainder[c],carried[d]).sum())
        nominal[side]={"original_seat_to_misclassified_patch_pairs":count,
                       "new_carried_seat_to_remaining_body_pairs":remaining_hits,
                       "same_body_patch_triangles":len(patches),
                       "touching_original_seat_pids":np.unique(seat_ids[a[contact]]).tolist()}
        if not count or remaining_hits:
            raise ValueError(f"Unexpected nominal geometry on {side}: {nominal[side]}")
    return {"fe_ownership":ownership,"nominal_source_comparison":nominal}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key",type=Path)
    parser.add_argument("vehicle",type=Path)
    parser.add_argument("split",type=Path)
    args=parser.parse_args()
    print(json.dumps(check(args.vehicle,args.split,args.key),indent=2))
