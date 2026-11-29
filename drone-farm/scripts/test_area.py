"""Checks for the area (downward camera) survey planner, on the field_test world.

Run from the scripts/ folder:  python3 test_area.py
"""
import math
import sys

import occupancy_grid as og
from lidar_navigation import area_plan as ap

BOUNDS = (-5.0, 22.0, -5.0, 27.0)          # north_min, north_max, east_min, east_max
POLES = [(12.0, 8.0, 0.3), (6.0, 17.0, 0.3), (19.0, 12.0, 0.3), (14.0, 4.0, 0.5)]
SHED = (16.0, 22.0, 2.0, 3.0)              # centre north, east, size north, size east


def solid(n, e, pad=0.0):
    if any(math.hypot(n - pn, e - pe) <= r + pad for pn, pe, r in POLES):
        return True
    return abs(n - SHED[0]) <= SHED[2] / 2 + pad and abs(e - SHED[1]) <= SHED[3] / 2 + pad


def build(res=0.5):
    g = og.OccupancyGrid(*BOUNDS, resolution_m=res, max_range_m=10.0)
    for r in range(g.rows):
        for c in range(g.cols):
            n, e = g.min_north_m + r * res, g.min_east_m + c * res
            i = r * g.cols + c
            g.seen[i], g.log_odds[i] = True, (4.0 if solid(n, e, 0.01) else -2.0)
    return g


def is_free_fn(g, margin=1.0):
    def is_free(n, e):
        if not (BOUNDS[0] <= n <= BOUNDS[1] and BOUNDS[2] <= e <= BOUNDS[3]):
            return False
        return not g.is_blocked(n, e, margin)
    return is_free


def check(c, m):
    print(("ok   " if c else "FAIL ") + m)
    return bool(c)


if __name__ == "__main__":
    ok = True
    g = build()
    free = is_free_fn(g)
    cam = ap.DownCamera()
    for alt in (1.5, 3.0, 6.0):
        plan = ap.plan_area(g, free, BOUNDS, alt, cam, start=(0.0, 0.0))
        again = ap.plan_area(g, free, BOUNDS, alt, cam, start=(0.0, 0.0))
        lanes = [s for s in plan.stops if s.kind == "lane"]
        tag = f"alt {alt:g} m"
        ok &= check(plan.fraction >= 0.97, f"{tag}: ground covered {plan.fraction:.1%} (>= 97%)")
        ok &= check(all(free(v.north, v.east) for s in plan.stops for v in s.views),
                    f"{tag}: every photo position is free to fly")
        ok &= check(all(v.yaw == 0.0 for s in plan.stops for v in s.views),
                    f"{tag}: one fixed heading for every photo")
        across = cam.across(alt)
        es = sorted({round(s.points[0][1], 3) for s in lanes})
        gaps = [b - a for a, b in zip(es, es[1:])]
        ok &= check(not gaps or max(gaps) <= across * (1 - cam.side_overlap) + 1e-6,
                    f"{tag}: lane spacing <= {across * (1 - cam.side_overlap):.2f} m "
                    f"({len(es)} lane lines)")
        ok &= check([(s.kind, s.points) for s in plan.stops] == [(s.kind, s.points) for s in again.stops],
                    f"{tag}: deterministic")
        print(f"     {plan.photos} photos, {len([s for s in plan.stops if s.kind == 'point'])} fill-in points, "
              f"~{plan.flight_m:.0f} m of flying")
    # a field with no obstacles at all needs no fill-in points
    clear = og.OccupancyGrid(*BOUNDS, resolution_m=0.5, max_range_m=10.0)
    for i in range(len(clear.seen)):
        clear.seen[i], clear.log_odds[i] = True, -2.0
    p = ap.plan_area(clear, is_free_fn(clear), BOUNDS, 3.0, cam)
    ok &= check(p.fraction >= 0.99 and all(s.kind == "lane" for s in p.stops),
                f"empty field: {p.fraction:.1%} covered by lanes alone")
    print("ALL OK" if ok else "SOME FAILED")
    sys.exit(0 if ok else 1)
