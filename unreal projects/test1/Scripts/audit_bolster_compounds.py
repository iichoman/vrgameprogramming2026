"""Continuous last-approach check using cooked Camry shell, fixture and seat hulls."""
import argparse
from collections import Counter
from pathlib import Path

from audit_glazing_flange_cells import BODY_CENTER, bounds, convex_candidate, grid_cells, hulls


# Centimetres in the source CAD frame, after import into Unreal handedness.
PARTS = {
    "L": ("bcedce0b6d18b9e699bdbd90b316d616", (-346.51495, -63.330955, 71.728495)),
    "R": ("160b2a1dff135e42b61849c852f746a6", (-346.75325, 63.410745, 72.076915)),
}
FIXTURE = ("22e5ffe27a660027bb77cd8b80456814", (-322.4998, .002, 44.49574))
START = (4., 0., 1.)
ALIGNED = (0., 0., 2.)
MOUNTED = (0., 0., 0.)


def audit(cache, shell, fixture=FIXTURE[0], left=PARTS["L"][0], right=PARTS["R"][0]):
    # The convex hull of the endpoints is the continuous swept volume when the
    # part's orientation is constant and its translation is along a segment.
    moving = []
    grid = {}
    counts = Counter()
    for side, (_, center) in PARTS.items():
        key = left if side == "L" else right
        for index, vertices in enumerate(hulls(cache / (key+".hulls"), center)):
            for phase, first, last in (("align", START, ALIGNED),
                                       ("lower", ALIGNED, MOUNTED)):
                points = [tuple(x+d for x, d in zip(point, delta))
                          for delta in (first, last) for point in vertices]
                low, high = bounds(points)
                for cell in grid_cells(low, high):
                    grid.setdefault(cell, []).append(len(moving))
                moving.append((side, phase, index, points, low, high))
    for target, key, center in (("shell", shell, BODY_CENTER), ("fixture", fixture, FIXTURE[1])):
        for static in hulls(cache / (key+".hulls"), center):
            low, high = bounds(static)
            candidates = {i for cell in grid_cells(low, high) for i in grid.get(cell, ())}
            for i in candidates:
                side, phase, _, swept, a, b = moving[i]
                if any(a[k] > high[k] or b[k] < low[k] for k in range(3)):
                    continue
                if convex_candidate(static, swept):
                    counts[side, phase, target] += 1
    for side in PARTS:
        for phase in ("align", "lower"):
            print(side, phase, *(f"{target}={counts[side,phase,target]}" for target in ("shell", "fixture")))
    return sum(counts.values())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cache", type=Path)
    parser.add_argument("--shell", required=True, help="Body hull-cache fingerprint")
    parser.add_argument("--fixture", default=FIXTURE[0], help="Rear fixtures hull-cache fingerprint")
    parser.add_argument("--left", default=PARTS["L"][0], help="Left bolster hull-cache fingerprint")
    parser.add_argument("--right", default=PARTS["R"][0], help="Right bolster hull-cache fingerprint")
    args = parser.parse_args()
    raise SystemExit(int(audit(args.cache, args.shell, args.fixture, args.left, args.right) != 0))
