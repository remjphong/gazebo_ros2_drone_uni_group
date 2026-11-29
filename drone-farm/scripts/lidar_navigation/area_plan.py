"""Planning an area survey for a downward-looking camera: parallel lanes over
the whole flight area, like mowing a lawn, with photos along each lane.

Like survey_plan.py this works on the map alone (nothing flies). It returns
the same kinds of objects (Stop, View, SurveyPlan), so the same flight code
can fly it. The lidar is only a safety sensor here: lanes are cut wherever
the planner says the drone may not fly (obstacles plus the safety margin),
and a few extra viewpoints fill in the ground those cuts leave unseen.

Assumed camera mounting: looking straight down, the image's wide side across
the direction of travel, and a fixed heading for every lane (north by
default), so all photos have the same orientation and the drone never has to
turn along a lane.
"""

import math
from dataclasses import dataclass

from occupancy_grid import OCC_THRESHOLD

from .survey_plan import Stop, SurveyPlan, View, _euclid, _line_free, order_stops


EDGE_SLACK_M = 0.4          # how far outer lanes lean towards the area's edge


@dataclass(frozen=True)
class DownCamera:
    hfov_deg: float = 69.0        # across the track
    vfov_deg: float = 42.0        # along the track
    side_overlap: float = 0.3     # share of a photo shared with the next lane
    forward_overlap: float = 0.4  # share shared with the next photo on a lane
    use: float = 0.9              # trust only this share of the field of view

    def across(self, altitude_m):
        return 2.0 * altitude_m * math.tan(math.radians(self.hfov_deg / 2)) * self.use

    def along(self, altitude_m):
        return 2.0 * altitude_m * math.tan(math.radians(self.vfov_deg / 2)) * self.use


def _cell_centres(grid, bounds):
    """(row, col, north, east) of the ground cells inside bounds that are not
    obstacles."""
    min_n, max_n, min_e, max_e = bounds
    res = grid.resolution_m
    out = []
    for r in range(grid.rows):
        n = grid.min_north_m + r * res
        if not min_n <= n <= max_n:
            continue
        for c in range(grid.cols):
            e = grid.min_east_m + c * res
            if not min_e <= e <= max_e:
                continue
            i = r * grid.cols + c
            if grid.seen[i] and grid.log_odds[i] > OCC_THRESHOLD:
                continue                       # an obstacle, not ground
            out.append((n, e))
    return out


def _covers(camera, altitude_m, view, n, e):
    """Is the ground point (n, e) inside the photo taken at `view`?"""
    dn, de = n - view.north, e - view.east
    yaw = math.radians(view.yaw)
    along = dn * math.cos(yaw) + de * math.sin(yaw)         # image up
    across = -dn * math.sin(yaw) + de * math.cos(yaw)
    return (abs(along) <= camera.along(altitude_m) / 2 + 1e-9
            and abs(across) <= camera.across(altitude_m) / 2 + 1e-9)


def covered_ground(camera, altitude_m, points, views):
    """Indices of the ground points that some photo shows."""
    out = set()
    for k, (n, e) in enumerate(points):
        for v in views:
            if _covers(camera, altitude_m, v, n, e):
                out.add(k)
                break
    return out


def _lane_positions(lo, hi, across, side_overlap):
    """East positions of the lanes, evenly spread so photos overlap by at
    least side_overlap and the edges of the area are covered."""
    span = hi - lo
    step = across * (1.0 - side_overlap)
    if span <= across:
        return [lo + span / 2]
    # The outer lanes sit a little closer to the edge than "just reaching it",
    # so the drone being off its line by a few tens of centimetres does not
    # leave the edge of the area unphotographed.
    first = max(lo, lo + across / 2 - EDGE_SLACK_M)
    last = min(hi, hi - across / 2 + EDGE_SLACK_M)
    count = math.ceil((last - first) / step) + 1
    return [first + (last - first) * k / (count - 1) for k in range(count)]


def _free_runs(is_free, e, min_n, max_n, step=0.25):
    runs, cur = [], None
    n = min_n
    while n <= max_n + 1e-9:
        if is_free(n, e):
            cur = [n, n] if cur is None else [cur[0], n]
        elif cur is not None:
            runs.append(cur)
            cur = None
        n += step
    if cur is not None:
        runs.append(cur)
    return runs


def _photo_positions(a, b, spacing):
    length = b - a
    count = max(1, math.ceil(length / spacing))
    return [a + length * k / count for k in range(count + 1)] if length > 1e-6 else [a]


def _fill_gaps(camera, altitude_m, points, covered, is_free, yaw, step_m=0.5, limit=60):
    """Extra single viewpoints for ground the lanes left unseen (beside
    obstacles). Greedy: each one shows the most still-unseen ground."""
    missing = set(range(len(points))) - covered
    if not missing:
        return [], covered
    cand = []
    reach_n, reach_e = camera.along(altitude_m) / 2, camera.across(altitude_m) / 2
    seen_cand = set()
    for k in missing:
        pn, pe = points[k]
        n0 = round((pn - reach_n) / step_m) * step_m
        while n0 <= pn + reach_n:
            e0 = round((pe - reach_e) / step_m) * step_m
            while e0 <= pe + reach_e:
                key = (round(n0 / step_m), round(e0 / step_m))
                if key not in seen_cand:
                    seen_cand.add(key)
                    if is_free(n0, e0):
                        cand.append(View(n0, e0, yaw))
                e0 += step_m
            n0 += step_m
    extra = []
    for _ in range(limit):
        best, best_hit = None, set()
        for v in cand:
            hit = {k for k in missing if _covers(camera, altitude_m, v, *points[k])}
            if len(hit) > len(best_hit):
                best, best_hit = v, hit
        if not best_hit:
            break
        extra.append(Stop("point", [(best.north, best.east)], [best], 0.0))
        missing -= best_hit
        covered = covered | best_hit
    return extra, covered


def _trim_to_needed(camera, altitude_m, stops, left):
    """Keep only the part of each stop that still shows ground not yet
    photographed (a lane is cut to its first and last useful photo)."""
    out = []
    for st in stops:
        useful = [k for k, v in enumerate(st.views)
                  if any(_covers(camera, altitude_m, v, n, e) for n, e in left)]
        if not useful:
            continue
        views = st.views[useful[0]:useful[-1] + 1]
        if st.kind == "lane" and len(views) >= 2:
            pts = [(views[0].north, views[0].east), (views[-1].north, views[-1].east)]
            out.append(Stop("lane", pts, views, st.standoff_m))
        else:
            v = views[0]
            out.append(Stop("point", [(v.north, v.east)], [v], st.standoff_m))
    return out


def plan_area(grid, is_free, bounds, altitude_m, camera=None, start=(0.0, 0.0),
              dist=_euclid, yaw=0.0, done_views=()):
    """Plan lanes over the whole of `bounds` = (min_north, max_north,
    min_east, max_east). is_free(north, east): True where the drone may fly.

    Lanes run north-south at a fixed heading `yaw`. Returns a SurveyPlan whose
    `faces` are the ground cells to be photographed (positions, not Face
    objects) and whose `covered` counts those that a photo shows."""
    camera = camera or DownCamera()
    min_n, max_n, min_e, max_e = bounds
    across = camera.across(altitude_m)
    along = camera.along(altitude_m)
    spacing = along * (1.0 - camera.forward_overlap)

    stops = []
    for e in _lane_positions(min_e, max_e, across, camera.side_overlap):
        for a, b in _free_runs(is_free, e, min_n, max_n):
            if b - a < 0.5:
                continue
            ns = _photo_positions(a, b, spacing)
            views = [View(n, e, yaw) for n in ns]
            stops.append(Stop("lane", [(ns[0], e), (ns[-1], e)], views, altitude_m))

    points = _cell_centres(grid, bounds)
    plan = SurveyPlan()
    plan.faces = points
    views = [v for s in stops for v in s.views]
    covered = covered_ground(camera, altitude_m, points, views)
    extra, covered = _fill_gaps(camera, altitude_m, points, covered, is_free, yaw)
    stops += extra
    if done_views:
        done = covered_ground(camera, altitude_m, points, list(done_views))
        left = [points[k] for k in range(len(points)) if k not in done]
        stops = _trim_to_needed(camera, altitude_m, stops, left)
        covered = covered | done
    plan.stops, plan.flight_m = order_stops(stops, start, dist)
    plan.covered = len(covered)
    plan.unreachable = [points[k] for k in sorted(set(range(len(points))) - covered)]
    return plan
