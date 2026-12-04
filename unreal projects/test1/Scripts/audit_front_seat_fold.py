"""Geometric screen of a forward-folding Camry front seat, in vehicle cm.

Run with the ProcessModules OBJ directory and the FrontSource attachment OBJ
directory. The two recliner control centres estimate an axis. Angles are
experimental. Cushion contact is sampled on rigid, undeformed source meshes.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from audit_rear_seat_entry import TriangleTree, candidate_pairs, sat, triangles, united


def installed_surfaces(vehicle, attachments, records, side, low, high):
    """Installed chassis, trim, rear fixtures and the previously mounted seat."""
    from extract_rear_seat import GROUPS
    pieces=[]
    if side=="R":
        pieces.append(triangles(attachments/"SM_Seat_Front_Attachment_L_Dark.obj"))
    for mesh in records:
        group=mesh["category"]
        if not mesh["visible"] or group.startswith("Door_") or group in {"Windshield","RearGlass","Seat_Front_"+side}:
            continue
        if side=="L" and group=="Seat_Front_R":
            continue
        lo,hi=np.array(mesh["bounds_m"])*100
        if (np.array([lo[0],-hi[1],lo[2]])>high).any() or (np.array([hi[0],-lo[1],hi[2]])<low).any():
            continue
        path=vehicle/mesh["filename"]
        if mesh["name"]=="SM_CamryFull_Body_InterfaceReview_MetalDark_01":
            path=attachments/"SM_Body_InterfaceReview_Remainder_Dark.obj"
        faces,pids=triangles(path)
        keep=((faces.min(1)<=high)&(faces.max(1)>=low)).all(1)
        if group=="Seat_Rear":
            keep&=np.isin(pids,GROUPS["Seat_Rear_Fixtures"])
        if keep.any():
            pieces.append((faces[keep],pids[keep]))
    return united(pieces)


def intersecting_faces(first, tree, second):
    first_ids,second_ids=candidate_pairs(tree,TriangleTree(second),np.zeros(3))
    for start in range(0,len(first_ids),8192):
        lhs=first_ids[start:start+8192]
        hits=sat(first[lhs],second[second_ids[start:start+8192]])
        yield lhs[hits]


def recliner(points,ids,side):
    if side=="L":
        controls=(2005013,2005006)
        moving={2005005,2005006,2005008,2005009,2005010,2005012,2005013,2005014,2005015,
                2005016,2005031,2005032,2005033,2005034,2005035,2005036,2005047,2005049,2005052,2005053}
        top,bottom=2005049,2005050
    else:
        controls=(2000880,2000878)
        moving={*range(2000872,2000888),2000919,2000929,2001053,2001054}
        top,bottom=2000919,2000920
    def center(pid):
        part=points[ids==pid]
        return .5*(part.min((0,1))+part.max((0,1)))
    a,b=(center(i) for i in controls)
    axis=(b-a)/np.linalg.norm(b-a)
    return a,b,axis,np.isin(ids,list(moving)),top,bottom,controls


def rotate_about_axis(points,origin,axis,degrees):
    angle=np.deg2rad(degrees)
    d=points-origin
    return origin+d*np.cos(angle)+np.cross(axis,d)*np.sin(angle)+np.sum(d*axis,axis=-1)[...,None]*axis*(1-np.cos(angle))


def screen(vehicle, attachments, side, in_cabin=False):
    records=json.loads((vehicle/"manifest.json").read_text(encoding="utf8"))["meshes"]
    inputs=[triangles(vehicle/m["filename"]) for m in records if m["category"]=="Seat_Front_"+side]
    inputs.append(triangles(attachments/f"SM_Seat_Front_Attachment_{side}_Dark.obj"))
    points,ids=united(inputs)
    a,b,axis,mask,top,bottom,controls=recliner(points,ids,side)
    fixed,back=points[~mask],points[mask]
    cushion=points[ids==bottom]
    tree=TriangleTree(cushion)
    if in_cabin:
        radius=np.linalg.norm(back.reshape(-1,3)-a,axis=1).max()
        body,body_ids=installed_surfaces(vehicle,attachments,records,side,a-radius,a+radius)
        body_tree=TriangleTree(body)
    measurements=[]
    for degrees in (range(0,61,5) if in_cabin else (0,15,30,45,60)):
        moved=rotate_about_axis(back,a,axis,degrees)
        extent=np.maximum(fixed.max((0,1)),moved.max((0,1)))-np.minimum(fixed.min((0,1)),moved.min((0,1)))
        facing=rotate_about_axis(points[ids==top],a,axis,degrees)
        count=sum(len(hits) for hits in intersecting_faces(cushion,tree,facing))
        row={"test_deg":degrees,"length_width_height_cm":extent.round(2).tolist(),
             "back_cushion_intersecting_face_pairs":count}
        if in_cabin:
            hits=[body_ids[h] for h in intersecting_faces(body,body_tree,moved) if len(h)]
            row["installed_intersection_pairs"]=sum(map(len,hits))
            row["installed_hit_pids"]=np.unique(np.concatenate(hits)).tolist() if hits else []
        measurements.append(row)
    return {"side":side,"source_axis_control_pids":controls,"axis_points_cm":[a.tolist(),b.tolist()],"samples":measurements}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vehicle",type=Path)
    parser.add_argument("attachments",type=Path)
    parser.add_argument("--at-mount",action="store_true",
                        help="Screen independent, rigid supplied poses at the same base mounting datum in five-degree increments.")
    args=parser.parse_args()
    print(json.dumps([screen(args.vehicle,args.attachments,s,args.at_mount) for s in ("L","R")],indent=2))
