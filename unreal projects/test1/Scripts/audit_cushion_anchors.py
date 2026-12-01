"""Locate the two Camry v5a rear cushion attachment datums from original FE node sets.
Usage: python audit_cushion_anchors.py CAMRY_KEY REAR_SPLIT_OBJ_DIR
Frame is Unreal cm, Y reflected, before vehicle origin correction."""
import argparse
from collections import defaultdict
import json
from pathlib import Path


def audit(key,split):
    source_groups={2100101:{2000980,2001010},2100102:{2000980,2001018}}
    mapping={};sets=defaultdict(set)
    with key.open(encoding="utf8") as stream:
        for row in stream:
            if row.startswith("*"):kind=row.strip();index=0;continue
            if row.startswith("$") or not row.strip():continue
            if kind=="*SET_NODE_LIST":
                if index==0:sid=int(row[:10])
                else:sets[sid].update(int(n) for n in row.split() if int(n))
            elif kind=="*CONSTRAINED_NODAL_RIGID_BODY":
                body=int(row[:10])
                if body in source_groups:mapping[body]=int(row[20:30])
            index+=1
    node_ids=set().union(*(sets[s] for s in mapping.values()))
    coord={};members=defaultdict(set)
    with key.open(encoding="utf8") as stream:
        for row in stream:
            if row.startswith("*"):kind=row.strip();continue
            if row.startswith("$") or not row.strip():continue
            if kind in ("*ELEMENT_SHELL","*ELEMENT_SOLID","*ELEMENT_BEAM","*ELEMENT_DISCRETE"):
                pid=int(row[8:16])
                fields=row[16:32] if kind in ("*ELEMENT_BEAM","*ELEMENT_DISCRETE") else row[16:]
                for n in node_ids.intersection(map(int,fields.split())):members[n].add(pid)
            elif kind=="*NODE":
                n=int(row[:8])
                if n in node_ids:
                    x,y,z=(float(row[i:i+16]) for i in (8,24,40))
                    coord[n]=(x*.1,-y*.1,z*.1)
    manifest=json.loads((split/"rear_seat.json").read_text(encoding="utf8"))
    meshes=[m for m in manifest["meshes"] if m["group"]=="Seat_Rear_Cushion"]
    center=[.5*(min(e["bounds_m"][0][i] for e in meshes)+max(e["bounds_m"][1][i] for e in meshes))
            *scale for i,scale in enumerate((100.,-100.,100.))]
    result={}
    for body,expected in source_groups.items():
        nodes=sets[mapping[body]]
        owners=set().union(*(members[n] for n in nodes))
        if owners!=expected:raise ValueError(f"Original ownership changed for {body}: {owners}")
        position=[sum(coord[n][i] for n in nodes)/len(nodes) for i in range(3)]
        result[body]={"node_set":mapping[body],"nodes":len(nodes),"parts":sorted(owners),
                      "source_center_cm":position,"datum_in_cushion_cm":[a-b for a,b in zip(position,center)]}
    return {"cushion_center_cm":center,"rigid_sets":result}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key",type=Path)
    parser.add_argument("split",type=Path)
    args=parser.parse_args()
    print(json.dumps(audit(args.key,args.split),indent=2))
