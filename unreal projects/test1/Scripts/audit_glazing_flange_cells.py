"""List Camry flange cells requiring local refinement from a reference hull cache.

Pass a FactoryCollisionCache directory containing the reference 2.5 cm flange
and two pane hulls. Cache keys default to the audited UE 5.8 Camry import.
No Unreal instance, mesh editor, NumPy or SciPy is required.
"""
import argparse
import itertools
import math
import struct
import zlib
from pathlib import Path


BODY_MIN = (-471.2069, -91.32871, 13.99433)
BODY_CENTER = (-241.625945, -.0062, 79.242715)
PANES = {
    "Windshield": ("629151a3962ac78101b98a19d5d298ec", (-160.7249, .11587, 116.09965), 2.),
    "RearGlass": ("5e00ad67f85a57da27a21c446f24ace1", (-387.835, .25083, 121.55835), -2.),
}


def dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def subtract(a, b):
    return a[0]-b[0], a[1]-b[1], a[2]-b[2]


def cross(a, b):
    return a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]


def negate(a):
    return -a[0], -a[1], -a[2]


def convex_candidate(a, b, expansion_cm=0.):
    """GJK on two support clouds. A degenerate simplex is conservatively kept."""
    direction, simplex = (1., 0., 0.), []
    for _ in range(72):
        far_a = max(a, key=lambda v: dot(v, direction))
        near_b = min(b, key=lambda v: dot(v, direction))
        p = subtract(far_a, near_b)
        if expansion_cm:
            length = math.sqrt(dot(direction, direction))
            if length < 1.e-12:
                return True
            p = tuple(v + n*expansion_cm/length for v, n in zip(p, direction))
        if dot(p, direction) < -1.e-9:
            return False
        if p in simplex:
            return True
        simplex.insert(0, p)
        ao = negate(p)

        def line(other):
            edge = subtract(other, p)
            if dot(edge, ao) > 0:
                return [p, other], cross(cross(edge, ao), edge)
            return [p], ao

        if len(simplex) == 1:
            direction = ao
        elif len(simplex) == 2:
            simplex, direction = line(simplex[1])
        elif len(simplex) == 3:
            ab, ac = subtract(simplex[1], p), subtract(simplex[2], p)
            n = cross(ab, ac)
            if dot(cross(n, ac), ao) > 0:
                simplex, direction = line(simplex[2] if dot(ac, ao) > 0 else simplex[1])
            elif dot(cross(ab, n), ao) > 0:
                simplex, direction = line(simplex[1])
            elif dot(n, ao) > 0:
                direction = n
            else:
                simplex[1], simplex[2] = simplex[2], simplex[1]
                direction = negate(n)
        else:
            for i, j, k in ((1, 2, 3), (2, 3, 1), (3, 1, 2)):
                n = cross(subtract(simplex[i], p), subtract(simplex[j], p))
                if dot(n, subtract(simplex[k], p)) > 0:
                    n = negate(n)
                if dot(n, ao) > 0:
                    simplex, direction = [p, simplex[i], simplex[j]], n
                    break
            else:
                return True
        if dot(direction, direction) < 1.e-24:
            return True
    return True


def bounds(vertices):
    return (tuple(min(p[k] for p in vertices) for k in range(3)),
            tuple(max(p[k] for p in vertices) for k in range(3)))


def hulls(path, center):
    with path.open("rb") as stream:
        magic, count = struct.unpack("<II", stream.read(8))
        if magic != 0x46434833 or not 0 < count <= 32_000:
            raise ValueError(f"Unknown hull format in {path}")
        for _ in range(count):
            size, length, crc = struct.unpack("<III", stream.read(12))
            payload = stream.read(length)
            if zlib.crc32(payload) != crc:
                raise ValueError(f"Damaged collision cache {path}")
            data = zlib.decompress(payload)
            if len(data) != 24*size:
                raise ValueError(f"Wrong vertex count in {path}")
            yield [(x+center[0], y+center[1], z+center[2])
                   for x, y, z in struct.iter_unpack("<3d", data)]


def grid_cells(low, high):
    axes = [range(math.floor(a/8), math.floor(b/8)+1) for a, b in zip(low, high)]
    return itertools.product(*axes)


def run(cache, body):
    for name, (key, center, dx) in PANES.items():
        for sweep in (False, True):
            moving, grid = [], {}
            for part in hulls(cache / (key+".hulls"), center):
                # The convex hull of two translated convexes represents the
                # continuous fixed-orientation insertion between those poses.
                if sweep:
                    part.extend([(x+dx, y, z+4.) for x, y, z in part])
                low, high = bounds(part)
                for cell in grid_cells(low, high):
                    grid.setdefault(cell, []).append(len(moving))
                moving.append((part, low, high))
            affected, pairs = set(), 0
            for points in hulls(cache / (body+".hulls"), BODY_CENTER):
                lo, hi = bounds(points)
                candidates = {i for cell in grid_cells(lo, hi) for i in grid.get(cell, ())}
                for i in candidates:
                    part, low, high = moving[i]
                    if any(low[k] > hi[k] or high[k] < lo[k] for k in range(3)):
                        continue
                    if convex_candidate(part, points):
                        pairs += 1
                        affected.add(tuple(math.floor(((lo[k]+hi[k])/2-BODY_MIN[k])/2.5) for k in range(3)))
            print(name, "sweep" if sweep else "nominal", f"{pairs} pairs, {len(affected)} parent cells")
            print(sorted(affected))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cache", type=Path)
    parser.add_argument("--body", default="05baef214987f8772437579bbb57e5dd")
    args = parser.parse_args()
    run(args.cache, args.body)
