"""Reassign the eight rigid FE rail/foot joint patches from the body review
mesh to the two front seat assemblies. Coordinates and triangles are retained.

python extract_front_seat_attachments.py PROCESS_OBJ_DIR OUTPUT_DIR CAMRY_KEY
"""
import argparse
import json
from pathlib import Path
from extract_rear_seat import write_groups
from audit_rear_seat_mass import cards, measure


def extract(source,output,key):
    inventory=json.loads((source/"manifest.json").read_text(encoding="utf-8"))
    original=next(m for m in inventory["meshes"] if m["name"]=="SM_CamryFull_Body_InterfaceReview_MetalDark_01")
    left=list(range(2005000,2005004))
    right=list(range(2001111,2001115))
    remaining=sorted(set(original["part_ids"])-set(left+right))
    if len(remaining)!=len(original["part_ids"])-8:
        raise ValueError("The eight expected attachment patches must exist in the body review mesh")
    groups={"Body_InterfaceReview_Remainder":remaining,"Seat_Front_Attachment_L":left,"Seat_Front_Attachment_R":right}
    write_groups(source,output,groups,"FrontSeatAttachments","front_seat_attachments")
    manifest=json.loads((output/"front_seat_attachments.json").read_text(encoding="utf-8"))
    if manifest["triangles"]!=original["triangles"]:
        raise ValueError("Split does not reproduce the source body triangle count")
    mass=measure(cards(key),output,{g:ids for g,ids in groups.items() if g.startswith("Seat_")},manifest["meshes"])
    print("Reassigned patch masses in kg:",json.dumps(mass))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("key",type=Path)
    args=p.parse_args()
    extract(args.source,args.output,args.key)
