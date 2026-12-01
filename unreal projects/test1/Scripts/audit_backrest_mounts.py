"""Check the Camry backrest hinge supports and upholstery against the actual UE hull cache.

Pass the shell, fixture, bolster and seatback keys for the SAME model revision.
The program checks the installed condition and the three measured segments for
each backrest, including the left backrest during insertion of the right one.
The test is geometric. Gripper, actuator, contact force and sensor behaviour
must be tested in a live process run.

To repeat the right backrest's measured middle interval from the project root:
  python Scripts/audit_backrest_mounts.py Saved/FactoryCollisionCache --verified-camry --side right --segment 3 --ingress-fraction .30 .70 --clearance-mm 1 --max-angle-deg .143 --max-linear-step-cm .25
"""
import argparse
from collections import Counter, defaultdict
import math
from pathlib import Path

from audit_glazing_flange_cells import BODY_CENTER, bounds, convex_candidate, grid_cells, hulls
from audit_bolster_compounds import FIXTURE, PARTS


CENTERS = {
    "shell": BODY_CENTER,
    "fixture": FIXTURE[1],
    "bolster_left": PARTS["L"][1],
    "bolster_right": PARTS["R"][1],
    "back_left": (-350.8752, -31.2171895, 81.32643),
    "back_right": (-350.90995, 21.9355485, 81.24216),
}
# Immutable source hulls from the measured Camry run, including boundary joins.
# A changed assembly must supply all six keys from its own run.
VERIFIED_CAMRY_KEYS = {
    "shell": "6361d3aaa97afe5cdac2f1b7b0579084",
    "fixture": "22e5ffe27a660027bb77cd8b80456814",
    "bolster_left": "bcedce0b6d18b9e699bdbd90b316d616",
    "bolster_right": "160b2a1dff135e42b61849c852f746a6",
    "back_left": "649ae35f8d404056b8d292a9eb111d64",
    "back_right": "9dc759423c8272b6dcf8171d9bdc86c8",
}
# Mounted to entry. Translation is vehicle-local cm. Angles are X, Y, Z in degrees.
ROUTES = {
    "back_left": [(0,0,0,0,0,0), (-.551797401,1.05416313,-.37454555,.433450157,-4.60955499,-3.14998467),
                  (.437236,.901451,2.53536,.834398,-5.43588,-2.31583), (0,0,14,0,-15,0)],
    "back_right": [(0,0,0,0,0,0), (.88002,-.06813565,.08188455,.0350424,.0521142,.1062693),
                   (5.8668,-.287571,.545897,.233616,.347428,.708462), (18,0,0,0,0,0)],
}


def quaternion(pose):
    rx, ry, rz = (math.radians(a)/2 for a in pose[3:])
    sx, sy, sz = map(math.sin, (rx, ry, rz))
    cx, cy, cz = map(math.cos, (rx, ry, rz))
    return (cx*cy*cz+sx*sy*sz, sx*cy*cz-cx*sy*sz,
            cx*sy*cz+sx*cy*sz, cx*cy*sz-sx*sy*cz)


def position(v, center, shift, q):
    w, x, y, z = q
    a, b, c = (s-t for s, t in zip(v, center))
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (center[0]+shift[0]+a+w*tx+y*tz-z*ty,
            center[1]+shift[1]+b+w*ty+z*tx-x*tz,
            center[2]+shift[2]+c+w*tz+x*ty-y*tx)


def curve(a, b, max_angle_deg, t0=0., t1=1., max_linear_cm=None):
    first, last = quaternion(a), quaternion(b)
    cosine = sum(x*y for x, y in zip(first,last))
    if cosine < 0:
        last = tuple(-x for x in last)
    angle = math.acos(min(1.,abs(cosine)))
    span = t1-t0
    steps = max(1, math.ceil(2*angle*span/math.radians(max_angle_deg)))
    if max_linear_cm is not None:
        steps = max(steps, math.ceil(math.dist(a[:3],b[:3])*span/max_linear_cm))
    for i in range(steps+1):
        t = t0+span*i/steps
        if angle < 1.e-8:
            s0, s1 = 1-t, t
        else:
            s0 = math.sin((1-t)*angle)/math.sin(angle)
            s1 = math.sin(t*angle)/math.sin(angle)
        q = tuple(s0*x+s1*y for x, y in zip(first,last))
        xyz = tuple(x+(y-x)*t for x,y in zip(a[:3], b[:3]))
        yield xyz, q, angle*span/steps


def audit(cache, keys, name, clearance_mm=0., max_angle_deg=.5, segment=None,
          ingress=(0., 1.), max_linear_cm=None):
    path = ROUTES[name]
    center = CENTERS[name]
    # Stream the complete shell separately. Only hulls within reach of these
    # small final moves are needed. Cache files include CRC and size checks.
    moving = list(hulls(cache/(keys[name]+".hulls"), center))
    moving_bounds = [bounds(h) for h in moving]
    radii = [max(math.dist(v,center) for v in h) for h in moving]
    travel = max(math.hypot(*p[:3]) for p in path)
    max_angle = max(2*math.acos(min(1.,abs(quaternion(p)[0]))) for p in path)
    clearance_cm = clearance_mm*.1
    reach = travel + 2*max(radii)*math.sin(max_angle/2) + 1. + clearance_cm
    low = tuple(min(b[0][k] for b in moving_bounds)-reach for k in range(3))
    high = tuple(max(b[1][k] for b in moving_bounds)+reach for k in range(3))
    by_cell, targets = defaultdict(list), []
    roles = ["shell", "fixture", "bolster_left", "bolster_right"]
    if name == "back_right":
        roles.append("back_left")
    for role in roles:
        for static in hulls(cache/(keys[role]+".hulls"), CENTERS[role]):
            lo,hi=bounds(static)
            if any(x>v or y<u for x,y,u,v in zip(lo,hi,low,high)):
                continue
            index=len(targets)
            targets.append((role, static, lo, hi))
            for cell in grid_cells(lo,hi):
                by_cell[cell].append(index)
    counts=Counter()
    for phase, (a,b) in enumerate(zip(path,path[1:]),start=1):
        if segment is not None and segment != phase:
            continue
        # Stored routes start at the mounted pose; travel through the factory
        # starts at the outer endpoint. Fractions always mean ingress progress.
        stops=list(curve(a,b,max_angle_deg,1.-ingress[1],1.-ingress[0],max_linear_cm))
        for (p0,q0,_),(p1,q1,half_angle) in zip(stops,stops[1:]):
            for points,radius in zip(moving,radii):
                swept=[position(v,center,offset,q) for q,offset in ((q0,p0),(q1,p1)) for v in points]
                # Maximum arc-to-endpoint-chord deviation under SLERP. The
                # rotating swept hull is inside this inflated convex envelope.
                margin=clearance_cm+radius*(1-math.cos(half_angle))
                lo,hi=bounds(swept)
                lo,hi=tuple(v-margin for v in lo),tuple(v+margin for v in hi)
                candidates={i for cell in grid_cells(lo,hi) for i in by_cell.get(cell,())}
                for index in candidates:
                    tag,other,ol,oh=targets[index]
                    if all(x<=v and y>=u for x,y,u,v in zip(lo,hi,ol,oh)):
                        if convex_candidate(swept,other,margin):
                            counts[phase,tag]+=1
        matches={tag:n for (s,tag),n in counts.items() if s==phase}
        print(f"{name} segment {phase}: {len(stops)-1} swept intervals, "
              f"{sum(matches.values())} unresolved pairs {matches}",flush=True)
    return sum(counts.values())


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cache",type=Path)
    parser.add_argument("--verified-camry",action="store_true",help="Use the six immutable hull-cache keys measured on 2026-11-25")
    for name in CENTERS:
        parser.add_argument("--"+name.replace("_","-"))
    parser.add_argument("--clearance-mm",type=float,default=0.,help="Required physical gap over the complete segment")
    parser.add_argument("--max-angle-deg",type=float,default=.5,help="Maximum SLERP angle per swept envelope")
    parser.add_argument("--side",choices=("left","right"))
    parser.add_argument("--segment",type=int,choices=(1,2,3),help="1 is nearest the mounted pose")
    parser.add_argument("--ingress-fraction",type=float,nargs=2,metavar=("START","END"),
                        help="Check only this interval of ingress progress on the selected segment")
    parser.add_argument("--max-linear-step-cm",type=float,help="Maximum centre travel of each swept envelope")
    args=parser.parse_args()
    explicit_keys={name:getattr(args,name) for name in CENTERS if getattr(args,name) is not None}
    if args.verified_camry:
        if explicit_keys:
            parser.error("choose --verified-camry or all six explicit hull keys")
        keys=VERIFIED_CAMRY_KEYS
    else:
        if len(explicit_keys)!=len(CENTERS):
            parser.error("supply --verified-camry or all six hull keys from one run")
        keys=explicit_keys
    for role,key in keys.items():
        if not (args.cache/(key+".hulls")).is_file():
            parser.error(f"missing {role} hull cache {key} in {args.cache}")
    if not math.isfinite(args.clearance_mm) or args.clearance_mm<0. or not 0. < args.max_angle_deg <= 180.:
        parser.error("clearance must be finite and nonnegative, angle must be in (0,180] degrees")
    if args.ingress_fraction and (not args.segment or not 0.<=args.ingress_fraction[0]<args.ingress_fraction[1]<=1.):
        parser.error("ingress fractions require a segment and 0 <= START < END <= 1")
    if args.max_linear_step_cm is not None and not 0. < args.max_linear_step_cm < math.inf:
        parser.error("maximum linear step must be finite and positive")
    names = ["back_"+args.side] if args.side else ROUTES
    raise SystemExit(int(sum(audit(args.cache,keys,name,args.clearance_mm,args.max_angle_deg,args.segment,
                                  args.ingress_fraction or (0.,1.),args.max_linear_step_cm)
                            for name in names)>0))
