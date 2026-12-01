"""Sample the two bolster lead-ins against original FE triangles (requires NumPy).

python audit_rear_seat_entry.py PROCESS_OBJ_DIR REAR_SPLIT_OBJ_DIR
Both directories contain the OBJ exports, not Unreal packages. The result is
a discrete surface intersection audit. Chaos contacts, material thickness,
tool clearance, tracking deviations, seal pressure and fastening need their
own checks. Coordinates are vehicle-local centimetres, +X toward the front.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np


def triangles(path):
    vertices, indices, ids = [], [], []
    with path.open(encoding="utf-8") as stream:
        for row in stream:
            if row.startswith("v "):
                vertices.append(tuple(map(float,row.split()[1:4])))
            elif row.startswith("o "):
                pid=int(row.split("_",1)[0][3:])
            elif row.startswith("f "):
                face=[int(i)-1 for i in row.split()[1:]]
                for i in range(1,len(face)-1):
                    indices.append((face[0],face[i],face[i+1]))
                    ids.append(pid)
    return (np.asarray(vertices)*[100.,-100.,100.])[np.asarray(indices)], np.asarray(ids)


def united(items):
    vertices, ids=zip(*items)
    return np.concatenate(vertices), np.concatenate(ids)


class TriangleTree:
    def __init__(self, triangles):
        self.low=triangles.min(axis=1)
        self.high=triangles.max(axis=1)
        self.center=triangles.mean(axis=1)
        self.nodes=[]
        self.partition(np.arange(len(triangles)))

    def partition(self, ids):
        low=self.low[ids].min(axis=0)
        high=self.high[ids].max(axis=0)
        index=len(self.nodes)
        self.nodes.append(None)
        if len(ids)<=20:
            self.nodes[index]=(low,high,None,None,ids)
        else:
            axis=np.argmax(np.ptp(self.center[ids],axis=0))
            order=ids[np.argsort(self.center[ids,axis])]
            middle=len(ids)//2
            left=self.partition(order[:middle])
            right=self.partition(order[middle:])
            self.nodes[index]=(low,high,left,right,None)
        return index


def candidate_pairs(static, moving, offset):
    pairs_a, pairs_b=[],[]
    stack=[(0,0)]
    while stack:
        index_a,index_b=stack.pop()
        a0,a1,al,ar,a=static.nodes[index_a]
        b0,b1,bl,br,b=moving.nodes[index_b]
        if (a0>b1+offset).any() or (b0+offset>a1).any():
            continue
        if a is None and (b is not None or np.max(a1-a0)>np.max(b1-b0)):
            stack.extend(((al,index_b),(ar,index_b)))
        elif b is None:
            stack.extend(((index_a,bl),(index_a,br)))
        else:
            overlap=(static.low[a,None,:]<=moving.high[b][None,:,:]+offset)
            overlap&=(moving.low[b][None,:,:]+offset<=static.high[a,None,:])
            i,j=np.where(overlap.all(axis=2))
            pairs_a.extend(a[i])
            pairs_b.extend(b[j])
    return np.asarray(pairs_a,dtype=np.int64),np.asarray(pairs_b,dtype=np.int64)


def sat(a,b):
    """Triangle SAT including in-plane edge normals for coplanar pairs."""
    ea=np.roll(a,-1,axis=1)-a
    eb=np.roll(b,-1,axis=1)-b
    na=np.cross(ea[:,0],ea[:,1])
    nb=np.cross(eb[:,0],eb[:,1])
    axes=[na,nb]
    for i in range(3):
        axes.extend((np.cross(ea[:,i],na),np.cross(eb[:,i],nb)))
        for j in range(3):
            axes.append(np.cross(ea[:,i],eb[:,j]))
    active=np.ones(len(a),dtype=bool)
    for axis in axes:
        length=np.linalg.norm(axis,axis=1)
        n=axis/np.maximum(length,1e-16)[:,None]
        pa=np.einsum("kij,kj->ki",a,n)
        pb=np.einsum("kij,kj->ki",b,n)
        active&=(length<1e-10)|((pa.min(axis=1)<=pb.max(axis=1)+1e-8)&
                                (pb.min(axis=1)<=pa.max(axis=1)+1e-8))
    return active


def audit(vehicle, split, side, height):
    seat=json.loads((split/"rear_seat.json").read_text(encoding="utf-8"))
    manifest=json.loads((vehicle/"manifest.json").read_text(encoding="utf-8"))
    name="Seat_Rear_Bolster_"+side
    work, work_ids=united(triangles(split/m["filename"]) for m in seat["meshes"] if m["group"]==name)
    crop_low=work.min(axis=(0,1))-8
    crop_high=work.max(axis=(0,1))+8
    fixed=[triangles(split/m["filename"]) for m in seat["meshes"] if m["group"]=="Seat_Rear_Fixtures"]
    for mesh in manifest["meshes"]:
        group=mesh["category"]
        if (not mesh["visible"] or group.startswith(("Wheel_","Door_","Seat_")) or
                group in ("Windshield","RearGlass")):
            continue
        low,high=np.asarray(mesh["bounds_m"])*100
        if (crop_low>np.array([high[0],-low[1],high[2]])).any() or (crop_high<np.array([low[0],-high[1],low[2]])).any():
            continue
        t,ids=triangles(vehicle/mesh["filename"])
        keep=((t.min(axis=1)<=crop_high)&(t.max(axis=1)>=crop_low)).all(axis=1)
        if keep.any():
            fixed.append((t[keep],ids[keep]))
    body,body_ids=united(fixed)
    a,b=TriangleTree(body),TriangleTree(work)
    start=np.array([4.,0.,1.])
    above=np.array([0.,0.,height])
    trial_paths={"diagonal":np.linspace(start,np.zeros(3),17),
                 "align_then_lower":np.concatenate((np.linspace(start,above,17),np.linspace(above,np.zeros(3),11)))}
    results={}
    for recipe,poses in trial_paths.items():
        total=Counter()
        counts=[]
        for position in poses:
            ai,bi=candidate_pairs(a,b,position)
            mask=sat(body[ai],work[bi]+position)
            hits=Counter(zip(body_ids[ai[mask]].tolist(),work_ids[bi[mask]].tolist()))
            total.update(hits)
            counts.append(sum(hits.values()))
        results[recipe]={"sampled_poses":len(poses),"intersection_counts":counts,
                         "source_pairs":{f"{s}/{m}":n for (s,m),n in total.items()}}
    return {"part":name,"moving_triangles":len(work),"nearby_fixed_triangles":len(body),
            "lead_in_height_cm":height,"paths":results}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vehicle",type=Path)
    parser.add_argument("split",type=Path)
    parser.add_argument("--height-cm",type=float,default=2.)
    args=parser.parse_args()
    results=[audit(args.vehicle,args.split,side,args.height_cm) for side in ("L","R")]
    print(json.dumps(results,indent=2))
    raise SystemExit(int(any(any(r["paths"]["align_then_lower"]["intersection_counts"]) for r in results)))
