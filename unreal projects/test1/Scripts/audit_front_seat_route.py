"""Cross-check the implemented front-seat centre path against the source triangles.

python audit_front_seat_route.py PROCESS_OBJ_DIR ATTACHMENT_OBJ_DIR FactoryModuleStation.cpp
Requires NumPy. This samples the commanded part path; it does not certify the
continuous swept volume, loaded tracking or the wrist. Those also need Chaos.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import numpy as np
from audit_rear_seat_entry import triangles, united, TriangleTree, candidate_pairs, sat


def process_waypoints(source,side):
    text=source.read_text(encoding="utf8")
    literal=text.split("TArray<FSeatWaypoint> Front = {",1)[1].split("};",1)[0]
    route=[[float(v) for v in w.split(",")] for w in re.findall(r"\{([-\d,.]+)\}",literal)]
    if side=="L":
        start,n=map(int,re.search(r"Route.RemoveAt\((\d+),(\d+)\)",text).groups())
        del route[start:start+n]
    return np.asarray([*route,[0.,0.,0.,0.,0.]])


def quaternion(roll,pitch):
    a,b=.5*np.deg2rad([roll,pitch])
    return np.array([np.cos(a)*np.cos(b),np.sin(a)*np.cos(b),np.cos(a)*np.sin(b),-np.sin(a)*np.sin(b)])


def interpolated_rotation(start,end,frac):
    dot=np.dot(start,end)
    if dot<0:
        end=-end
        dot=-dot
    angle=np.arccos(np.clip(dot,-1.,1.))
    if angle<1e-8:
        q=start
    else:
        q=(np.sin((1-frac)*angle)*start+np.sin(frac*angle)*end)/np.sin(angle)
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def wrist_envelope(origin, normal):
    normal=np.asarray(normal,dtype=float)
    normal/=np.linalg.norm(normal)
    tangent=np.cross(normal,[0.,0.,1.])
    if np.linalg.norm(tangent)<.01:tangent=np.cross(normal,[1.,0.,0.])
    tangent/=np.linalg.norm(tangent)
    v=np.cross(normal,tangent)
    n=32
    radial=np.asarray([np.cos(2*np.pi*i/n)*tangent+np.sin(2*np.pi*i/n)*v for i in range(n)])
    faces=[]; groups=[]
    # Circumscribe the round pad and wrist. Origin is the measured shoe face;
    # physical wrist geometry extends 2..28 cm away from it along the normal.
    for group,r,start,end in ((1,6.,0.,2.),(2,3.,2.,28.)):
        ring=radial*(r/np.cos(np.pi/n))
        a=origin+normal*start+ring
        b=origin+normal*end+ring
        for i in range(n):
            j=(i+1)%n
            faces.extend(((a[i],a[j],b[j]),(a[i],b[j],b[i]),(origin+normal*start,a[j],a[i]),(origin+normal*end,b[i],b[j])))
            groups.extend([group]*4)
    return np.asarray(faces),np.asarray(groups)


def source_pad_candidates(faces,center,sign):
    """Find first outboard source triangle at the same X/Z probes as the cell."""
    u,v=faces[:,1]-faces[:,0],faces[:,2]-faces[:,0]
    det=u[:,0]*v[:,2]-v[:,0]*u[:,2]
    normals=np.cross(u,v)
    normals/=np.maximum(np.linalg.norm(normals,axis=1),1e-20)[:,None]
    result=[]
    for dx in (-16.,-8.,0.,8.,16.,24.):
        for dz in (-24.,-16.,-8.,0.,8.):
            px,pz=center[0]+dx,center[2]+dz
            s=np.divide((px-faces[:,0,0])*v[:,2]-(pz-faces[:,0,2])*v[:,0],det,out=np.zeros_like(det),where=np.abs(det)>1e-10)
            t=np.divide((pz-faces[:,0,2])*u[:,0]-(px-faces[:,0,0])*u[:,2],det,out=np.zeros_like(det),where=np.abs(det)>1e-10)
            valid=np.flatnonzero((np.abs(det)>1e-10)&(s>=0)&(t>=0)&(s+t<=1))
            if not len(valid):continue
            ys=faces[valid,0,1]+s[valid]*u[valid,1]+t[valid]*v[valid,1]
            index=valid[np.argmax(ys*sign)]
            n=normals[index].copy()
            if n[1]*sign<0:n=-n
            if n[1]*sign<.45:continue
            pt=np.array([px,faces[index,0,1]+s[index]*u[index,1]+t[index]*v[index,1],pz])
            result.append((pt,n))
    return result


def audit(side,vehicle,split,source,probe=None,manifest=None,scan=False):
    meshes=json.loads((vehicle/"manifest.json").read_text(encoding="utf8"))["meshes"]
    category="Seat_Front_"+side
    sign=1 if side=="R" else -1
    patches=triangles(split/("SM_Seat_Front_Attachment_"+side+"_Dark.obj"))
    moving,pids=united([patches,*[triangles(vehicle/e["filename"]) for e in meshes if e["category"]==category]])
    center=(moving.min(axis=(0,1))+moving.max(axis=(0,1)))*.5
    options=[]
    if scan:
        options=source_pad_candidates(moving,center,sign)
        envelopes=[wrist_envelope(pos,n) for pos,n in options]
        moving=np.concatenate([pair[0] for pair in envelopes])
        pids=np.concatenate([pair[1]+10*i for i,pair in enumerate(envelopes)])
    elif probe:
        modules=json.loads(manifest.read_text(encoding="utf8"))["modules"]
        origin=next(np.asarray(m["pivot_ue_cm"]) for m in modules if m["id"]==category)+probe[:3]
        moving,pids=wrist_envelope(origin,probe[3:])
    fixed=[]
    later={category,"Windshield","RearGlass"}
    if side=="R":
        later.add("Seat_Front_L")
    for e in meshes:
        group=e["category"]
        if not e["visible"] or group in later or group.startswith("Door_"):
            continue
        low,high=np.asarray(e["bounds_m"])*100
        delta_low=np.array([low[0],-high[1],low[2]])-center
        delta_high=np.array([high[0],-low[1],high[2]])-center
        # Conservative whole-vehicle crop covers the full 100 cm high moving
        # seat and its 140 cm lateral approach in either orientation.
        if (delta_low>[135,260,135]).any() or (delta_high<[-135,-260,-135]).any():
            continue
        path=split/"SM_Body_InterfaceReview_Remainder_Dark.obj" if e["name"]=="SM_CamryFull_Body_InterfaceReview_MetalDark_01" else vehicle/e["filename"]
        points,ids=triangles(path)
        extent_low=center+[-110,-245 if sign<0 else -65,-90]
        extent_high=center+[125,245 if sign>0 else 65,125]
        keep=((points.min(axis=1)<=extent_high)&(points.max(axis=1)>=extent_low)).all(axis=1)
        if keep.any():
            fixed.append((points[keep],ids[keep]))
    body,body_ids=united(fixed)
    del fixed
    body_tree=TriangleTree(body)
    route=process_waypoints(source,side)
    hit_counts=Counter()
    hit_steps={}
    samples=0
    cache={}
    for i,end in enumerate(route):
        start=route[max(0,i-1)]
        for frac in ((1.,) if i==0 else np.linspace(0.,1.,max(2,int(np.ceil(
                np.max(np.abs(end-start)/[3.,3.,3.,4.,4.]))))+1)[1:]):
            x,y,z=(start+(end-start)*frac)[:3]
            rotation=interpolated_rotation(quaternion(-sign*start[3],start[4]),quaternion(-sign*end[3],end[4]),frac)
            key=tuple(rotation.ravel().round(10))
            if key not in cache:
                shape=(moving-center)@rotation.T+center
                cache[key]=(shape,TriangleTree(shape))
            shape,tree=cache[key]
            if len(cache)>4:
                del cache[next(iter(cache))]
            offset=np.array([x,sign*y,z])
            a,b=candidate_pairs(body_tree,tree,offset)
            hits=sat(body[a],shape[b]+offset)
            pairs=list(zip(body_ids[a[hits]].tolist(),pids[b[hits]].tolist()))
            hit_counts.update(pairs)
            for pair in set(pairs):hit_steps.setdefault(pair,set()).add(i)
            samples+=1
    return {"side":side,"geometry":"shoe_and_wrist" if (probe or scan) else "seat","moving_triangles":len(moving),"installed_triangles":len(body),
            "path_samples":samples,"intersections":{f"{a}/{b}":n for (a,b),n in hit_counts.items()},
            "waypoints":{f"{a}/{b}":sorted(v) for (a,b),v in hit_steps.items()},
            "scan":[{"point_from_center_cm":(pos-center).tolist(),"normal":n.tolist(),
                     "triangle_intersections":sum(k for (_,part),k in hit_counts.items() if part//10==i)} for i,(pos,n) in enumerate(options)]}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vehicle",type=Path)
    parser.add_argument("split",type=Path)
    parser.add_argument("station_cpp",type=Path)
    parser.add_argument("--side",choices=("L","R"))
    parser.add_argument("--measured-shoe",type=float,nargs=6,metavar=("X","Y","Z","NX","NY","NZ"),
                        help="Actual local contact and normal from MODULE_PAD_SCAN for the specified side")
    parser.add_argument("--manifest",type=Path,help="process_vehicle_manifest.json supplying the visual origin")
    parser.add_argument("--scan",action="store_true",help="Search outboard source probe locations against the cabin wrist route.")
    args=parser.parse_args()
    if args.measured_shoe and not (args.side and args.manifest):parser.error("Measured shoe requires --side and --manifest")
    result=[audit(s,args.vehicle,args.split,args.station_cpp,args.measured_shoe,args.manifest,args.scan)
            for s in ((args.side,) if args.side else ("R","L"))]
    print(json.dumps(result,indent=2))
    if args.scan:
        failed=any(all(option["triangle_intersections"] for option in row["scan"]) for row in result)
    else:
        failed=any(row["intersections"] for row in result)
    raise SystemExit(int(failed))
