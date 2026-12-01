"""Estimate source-geometry foam indentation at a measured rear seat trial pose.

Usage: python audit_cushion_compression.py CAMRY_KEY REAR_SPLIT_OBJS --height 1.825
Units: input translation cm, angle degrees; nominal material law in MPa.
This is an offline loading estimate. It does not deform the runtime part or
replace real contact or release-force calibration. Requires NumPy.
"""
import argparse
from collections import defaultdict
import heapq
import json
from pathlib import Path
import numpy as np
from audit_rear_seat_entry import TriangleTree, triangles, united


def curves(key):
    parts,foams,tables={}, {}, {}
    with key.open(encoding="utf8") as source:
        for row in source:
            if row.startswith("$") or not row.strip():continue
            if row.startswith("*"):
                kind=row.strip()
                i=0
                if kind.startswith("*ELEMENT"):break
                continue
            if kind=="*PART" and i==1:parts[int(row[:10])]=int(row[20:30])
            if kind=="*MAT_LOW_DENSITY_FOAM" and i==0:
                foams[int(row[:10])]=int(row[30:40])
            if kind=="*DEFINE_CURVE":
                if i==0:
                    curve=int(row[:10]); tables[curve]=[(0.,0.)]
                else:
                    values=row.split()
                    if len(values)>=2:tables[curve].append(tuple(map(float,values[:2])))
            i+=1
    return {pid:np.asarray(sorted(set(tables[foams[mid]]))) for pid,mid in parts.items() if mid in foams}


class Surface:
    def __init__(self,faces):
        self.t=faces
        self.tree=TriangleTree(faces)
        self.a=faces[:,0]
        self.e=faces[:,1]-self.a
        self.f=faces[:,2]-self.a

    def hits(self,p,d):
        inv=1./np.where(np.abs(d)>1e-12,d,1e-12)
        stack=[0]; spans=[]
        while stack:
            k=stack.pop();lo,hi,l,r,ids=self.tree.nodes[k]
            lower=(lo-p)*inv; upper=(hi-p)*inv
            tmin=np.minimum(lower,upper).max();tmax=np.maximum(lower,upper).min()
            if tmin>tmax or tmax<0:continue
            if ids is None:stack.extend((l,r));continue
            h=np.cross(d,self.f[ids]);det=np.einsum("ij,ij->i",self.e[ids],h)
            nz=np.abs(det)>1e-12
            if not nz.any():continue
            ids,h,det=ids[nz],h[nz],det[nz]
            v=p-self.a[ids];q=np.cross(v,self.e[ids])
            u=np.einsum("ij,ij->i",v,h)/det
            w=q@d/det
            dist=np.einsum("ij,ij->i",self.f[ids],q)/det
            mask=(u>=-1e-10)&(w>=-1e-10)&(u+w<=1+1e-10)&(dist>1e-5)
            spans.extend(dist[mask])
        return np.unique(np.round(spans,7))

    def nearest(self,p):
        # Project to each triangle face if inside; otherwise onto its edges.
        best=np.inf;point=None;queue=[(0.,0)]
        while queue:
            distance,k=heapq.heappop(queue)
            if distance>best:break
            lo,hi,l,r,ids=self.tree.nodes[k]
            if ids is None:
                for child in (l,r):
                    a,b=self.tree.nodes[child][:2]
                    delta=np.maximum(0.,np.maximum(a-p,p-b))
                    bound=float(delta@delta)
                    if bound<best:heapq.heappush(queue,(bound,child))
                continue
            t=self.t[ids]; a,b,c=t[:,0],t[:,1],t[:,2]
            e=b-a; f=c-a; n=np.cross(e,f); n2=np.einsum("ij,ij->i",n,n)
            project=p-n*(np.einsum("ij,ij->i",p-a,n)/np.maximum(n2,1e-30))[:,None]
            candidates=[]
            valid=n2>1e-18
            for i in range(3):
                v=t[:,i];edge=t[:,(i+1)%3]-v
                proportion=np.einsum("ij,ij->i",p-v,edge)/np.maximum(np.einsum("ij,ij->i",edge,edge),1e-30)
                candidates.append(v+edge*proportion.clip(0.,1.)[:,None])
                valid&=np.einsum("ij,ij->i",np.cross(edge,project-v),n)>=-1e-12
            candidates.append(project[valid])
            q=np.concatenate(candidates);ds=np.sum((q-p)**2,axis=1);i=int(np.argmin(ds))
            if ds[i]<best:best=float(ds[i]);point=q[i]
        return float(np.sqrt(best)),point


def source_solids(key,pids):
    elements={pid:[] for pid in pids}
    nodes={}
    with key.open(encoding="utf8") as stream:
        for row in stream:
            if row.startswith("*"):kind=row.strip();continue
            if row.startswith("$") or not row.strip():continue
            if kind=="*ELEMENT_SOLID":
                pid=int(row[8:16])
                if pid in elements:
                    ids=tuple(map(int,row[16:].split()))
                    elements[pid].append(ids)
                    nodes.update(dict.fromkeys(ids))
            elif kind=="*NODE":
                nid=int(row[:8])
                if nid in nodes:
                    nodes[nid]=np.asarray([float(row[i:i+16]) for i in (8,24,40)])*[.1,-.1,.1]
    return {pid:np.asarray([[nodes[i] for i in cell] for cell in cells]) for pid,cells in elements.items()}


class Volume:
    """Point-in-material test using the original eight-node FE solids. The
    exported visual surface can contain internal/nonconforming faces."""
    def __init__(self,cells):
        center=cells.mean(axis=1)
        t=[]
        for a,b,c,d in ((0,1,2,3),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)):
            for tri in ((a,b,c),(a,c,d)):
                t.append(np.stack((center,*[cells[:,i] for i in tri]),axis=1))
        t=np.concatenate(t)
        bases=(t[:,1:]-t[:,:1]).transpose(0,2,1)
        valid=np.abs(np.linalg.det(bases))>1e-12
        t=t[valid];self.orig=t[:,0];self.inverse=np.linalg.inv(bases[valid])
        lo=np.floor(t.min(axis=1)/3.).astype(int)
        hi=np.floor(t.max(axis=1)/3.).astype(int)
        self.bins=defaultdict(list)
        for i,(low,high) in enumerate(zip(lo,hi)):
            for x in range(low[0],high[0]+1):
                for y in range(low[1],high[1]+1):
                    for z in range(low[2],high[2]+1):self.bins[x,y,z].append(i)

    def inside(self,points):
        result=np.zeros(len(points),dtype=bool);groups=defaultdict(list)
        for i,k in enumerate(np.floor(points/3.).astype(int)):groups[tuple(k)].append(i)
        for k,i in groups.items():
            ids=self.bins.get(k,[])
            if not ids:continue
            delta=points[i,None]-self.orig[ids]
            bary=np.einsum("tij,ptj->pti",self.inverse[ids],delta)
            result[i]=((bary.min(axis=2)>=-1e-8)&(bary.sum(axis=2)<=1.+1e-8)).any(axis=1)
        return result

    def chord(self,p,d,surface):
        intervals=surface.hits(p+d*1e-4,d)
        if not len(intervals):return 0.
        ends=p+intervals[:,None]*d
        exits=self.inside(ends-d*.005)&~self.inside(ends+d*.005)
        if not exits.any():return 0.
        return float(intervals[exits][0]+1e-4)


def quadrature(face,n):
    for i in range(n):
        for j in range(n-i):
            yield face[0]+((i+1/3)*(face[1]-face[0])+(j+1/3)*(face[2]-face[0]))/n
            if i+j+1<n:
                yield face[0]+((i+2/3)*(face[1]-face[0])+(j+2/3)*(face[2]-face[0]))/n


def estimate(foam, foam_volume, first_curve, counterpart, other_volume, other_curve, subdiv):
    low=foam.t.min(axis=(0,1)); high=foam.t.max(axis=(0,1))
    static=counterpart
    compliant=other_curve is not None
    # A nominal pressure model on compressible pads in series. An outer
    # bolster shell is a rigid counterpart in this particular estimate.
    sampled=0;area=0.;max_depth=0.;min_thickness=np.inf;scalar_force=0.;net=np.zeros(3)
    missing_chords=0;outside_curve=0;worst=None
    for face in static.t:
        if (face.min(axis=0)>high).any() or (face.max(axis=0)<low).any():continue
        # Only near a common surface can contact occur; nearest-vertex
        # bins alone would discard an already covered face.
        normal=np.cross(face[1]-face[0],face[2]-face[0]);size=np.linalg.norm(normal)
        if size<1e-10:continue
        face_normal=normal/size
        points=np.asarray(list(quadrature(face,subdiv)))
        for p in points[foam_volume.inside(points)]:
            depth,foot=foam.nearest(p)
            if depth<1e-4:continue
            unit=(p-foot)/depth
            thick=foam_volume.chord(foot,unit,foam)
            second=other_volume.chord(p,-unit,static) if compliant else 0.
            if thick<depth or (compliant and not second):missing_chords+=1;continue
            sigma_low,sigma_high=0.,float(first_curve[-1,1])
            if compliant:sigma_high=min(sigma_high,float(other_curve[-1,1]))
            max_depth_from_curve=thick*np.interp(sigma_high,first_curve[:,1],first_curve[:,0])
            if compliant:max_depth_from_curve+=second*np.interp(sigma_high,other_curve[:,1],other_curve[:,0])
            if depth>max_depth_from_curve:
                outside_curve+=1
                continue
            for _ in range(30):
                s=.5*(sigma_low+sigma_high)
                d=thick*np.interp(s,first_curve[:,1],first_curve[:,0])
                if compliant:d+=second*np.interp(s,other_curve[:,1],other_curve[:,0])
                if d<depth:sigma_low=s
                else:sigma_high=s
            projected=.5*size*abs(np.dot(face_normal,unit))/(subdiv*subdiv)
            force=sigma_high*projected*100. # MPa × cm² = 100 N
            net+=force*unit
            sampled+=1;area+=projected;scalar_force+=force
            min_thickness=min(min_thickness,thick)
            if depth>max_depth:
                max_depth=depth
                worst={"depth_mm":depth*10,"moving_chord_mm":thick*10,
                       "counterpart_chord_mm":second*10,"pressure_MPa":sigma_high}
    return {"compressible_counterpart":compliant,"contact_samples":sampled,
            "unresolved_chords":missing_chords,"outside_source_curve":outside_curve,"projected_area_cm2":area,
            "minimum_resolved_chord_mm":min_thickness*10 if sampled else None,
            "load_magnitude_sum_N":scalar_force,"resultant_on_first_foam_N":net.tolist(),"deepest":worst}


def run(key,split,pose,subdiv,pairs,vehicle=None):
    definitions=curves(key)
    directories=[(split,json.loads((split/"rear_seat.json").read_text(encoding="utf8")))]
    if vehicle is not None:
        directories.append((vehicle,json.loads((vehicle/"manifest.json").read_text(encoding="utf8"))))
    pivot=np.array([-310.9315,.333445,45.23611])
    x,y,z,roll,pitch,yaw=pose
    rx,ry,rz=np.deg2rad([roll,pitch,yaw])
    cx,cy,cz=np.cos([rx,ry,rz]);sx,sy,sz=np.sin([rx,ry,rz])
    rotation=np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])@np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]])@np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]])
    moving={2000980,2001015}
    def transform(data,pid):
        return (data-pivot)@rotation.T+pivot+[x,y,z] if pid in moving else data
    pids={pid for pair in pairs for pid in pair}
    surfaces={}
    for pid in pids:
        for folder,manifest in directories:
            paths=[folder/e["filename"] for e in manifest["meshes"] if pid in e["part_ids"]]
            if paths:
                faces,ids=united(triangles(path) for path in paths)
                surfaces[pid]=Surface(transform(faces[ids==pid],pid))
                break
        if pid not in surfaces:raise ValueError(f"Missing source part geometry {pid}")
    solids=source_solids(key,pids.intersection(definitions))
    volumes={pid:Volume(transform(cells,pid)) for pid,cells in solids.items()}
    rows=[]
    for left,right in pairs:
        if left not in moving or right in moving:raise ValueError("Specify moving PID followed by obstacle PID.")
        if left in definitions:
            soft,other=left,right
        elif right in definitions:
            soft,other=right,left
        else:raise ValueError(f"Both parts of {left}/{right} are hard. A compressive law cannot resolve this contact.")
        row=estimate(surfaces[soft],volumes[soft],definitions[soft],surfaces[other],volumes.get(other),definitions.get(other),subdiv)
        row.update(moving_pid=left,counterpart=right,first_foam_pid=soft)
        row["resultant_on_workpiece_N"]=(np.asarray(row["resultant_on_first_foam_N"])*(1 if soft==left else -1)).tolist()
        rows.append(row)
    return {"height_cm":z,"pose_xyz_cm_roll_pitch_yaw_deg":pose,"triangle_subdivision":subdiv,
            "model":"Quasistatic normal loading at the specified interfaces; linear interpolation of the source nominal pressure/strain curve. Sliding, hysteresis, frame bending, snap retention and unresolvable chords are excluded.",
            "source_foam_elements":{pid:len(cells) for pid,cells in solids.items()},"interfaces":rows}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("key",type=Path)
    p.add_argument("split",type=Path)
    p.add_argument("--height",type=float,default=1.825)
    p.add_argument("--subdivision",type=int,default=4)
    p.add_argument("--pose",nargs=6,type=float,metavar=("X","Y","Z","ROLL","PITCH","YAW"))
    p.add_argument("--pair",action="append",help="MOVING_PID/STATIC_PID; repeat for multiple contact interfaces")
    p.add_argument("--vehicle-objs",type=Path,help="Optional full source OBJ inventory for parts outside the rear seat")
    a=p.parse_args()
    pose=a.pose or [-.0493415,-.587844,a.height,-.145166,-7.17339,-.0849582]
    pairs=[tuple(map(int,item.split("/"))) for item in a.pair] if a.pair else [(2001015,2001026),(2001015,2001030)]
    print(json.dumps(run(a.key,a.split,pose,a.subdivision,pairs,a.vehicle_objs),indent=2))
