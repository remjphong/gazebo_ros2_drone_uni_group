"""Checks for the survey planner, run on the obstacle course map.

Run from the scripts/ folder:  python3 test_survey.py
"""
import math
import sys
from lidar_navigation import survey_plan as sp
import occupancy_grid as og                         # the real grid code

MIN_N, MAX_N, MIN_E, MAX_E = -5.0, 22.0, -5.0, 27.0
ROWS = [(9.5, e, 15.0, 1.0) for e in (10.0, 14.0, 18.0, 22.0)]    # centre n, e, length, width
POLE = (4.0, 5.0, 1.5)


def inside_row(n, e, pad=0.0):
    return any(abs(n - cn) <= ln / 2 + pad and abs(e - ce) <= w / 2 + pad for cn, ce, ln, w in ROWS)


def inside_pole(n, e, pad=0.0):
    return math.hypot(n - POLE[0], e - POLE[1]) <= POLE[2] + pad


def build(hits_only=True, res=0.5):
    g = og.OccupancyGrid(MIN_N, MAX_N, MIN_E, MAX_E, resolution_m=res, max_range_m=10.0)
    for r in range(g.rows):
        for c in range(g.cols):
            n, e = g.min_north_m + r * res, g.min_east_m + c * res
            i = r * g.cols + c
            solid = inside_row(n, e, 0.01) or inside_pole(n, e, 0.01)
            if not solid:
                g.seen[i], g.log_odds[i] = True, -2.0
                continue
            # a surface cell: some 4-neighbour is open ground
            nb = [(n + res, e), (n - res, e), (n, e + res), (n, e - res)]
            surface = any(not (inside_row(a, b, 0.01) or inside_pole(a, b, 0.01)) for a, b in nb)
            if surface or not hits_only:
                g.seen[i], g.log_odds[i] = True, 4.0
    g._version += 1
    return g


def is_free_fn(g, margin=1.0):
    def is_free(n, e):
        if not (MIN_N <= n <= MAX_N and MIN_E <= e <= MAX_E):
            return False
        return not g.is_blocked(n, e, margin)
    return is_free


# ---------------- tests ----------------

from occupancy_grid import OccupancyGrid

def check(c, m):
    print(("ok   " if c else "FAIL ") + m); return bool(c)

ok = True
for hits in (True, False):
    g = build(hits); free = is_free_fn(g)
    a = sp.plan_survey(g, free, start=(0, 0)); b = sp.plan_survey(g, free, start=(0, 0))
    tag = "hits-only" if hits else "full"
    ok &= check(a.fraction >= 0.95, f"{tag}: coverage {a.fraction:.0%} >= 95%")
    lanes = [s for s in a.stops if s.kind == "lane"]
    es = sorted({round(s.points[0][1]) for s in lanes})
    ok &= check(es == [8, 12, 16, 20, 24], f"{tag}: lane lines at east {es}")
    ok &= check(all(v.yaw in (90, 270) or abs(v.yaw - 90) < 1 or abs(v.yaw - 270) < 1 for s in lanes for v in s.views), f"{tag}: lane yaw perpendicular to travel")
    ok &= check(all(free(v.north, v.east) for s in a.stops for v in s.views), f"{tag}: every photo position is free to fly")
    gaps = [math.dist(s.points[0], s.points[1]) / max(1, len(s.views) - 1) for s in lanes]
    ok &= check(all(1.0 <= x <= 1.6 for x in gaps), f"{tag}: photo spacing {min(gaps):.2f}-{max(gaps):.2f} m")
    ok &= check([(s.kind, s.points) for s in a.stops] == [(s.kind, s.points) for s in b.stops], f"{tag}: deterministic")
empty = OccupancyGrid(-5, 22, -5, 27, resolution_m=0.5, max_range_m=10.0)
p = sp.plan_survey(empty, lambda n, e: True)
ok &= check(p.stops == [] and p.fraction == 1.0, "empty map gives an empty plan")
print("ALL OK" if ok else "SOME FAILED"); sys.exit(0 if ok else 1)
