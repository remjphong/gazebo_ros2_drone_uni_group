"""Planning a survey: lanes along every obstacle surface, flown sideways so a
level, forward-facing camera looks straight at the surface.

Everything here works on the occupancy map alone (nothing flies), so a plan
can be made, checked and previewed on the ground:

  1. find_faces      the surfaces of the obstacles the lidar has seen, and
                     which way each one faces
  2. lanes           for each straight stretch of surface, a lane at a fixed
                     distance in front of it, with a photo position every
                     time the camera has moved on by one picture width
  3. gap filling     single viewpoints for what the lanes miss (corners,
                     round obstacles)
  4. order_stops     the order to fly them in, with short transits
  5. check           which surfaces the photos actually see (range, field of
                     view, viewing angle and line of sight), as a percentage

Directions are headings in degrees, 0 = north, 90 = east, like the rest of
the navigation code.
"""

import math
from dataclasses import dataclass, field

from occupancy_grid import OCC_THRESHOLD, _bresenham

from .exploration import cell_to_point


# ----------------------------------------------------------------------
# What the camera can use
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class Camera:
    """A level, forward-facing camera (the OakD-Lite RGB: 1920 x 1080, 69 deg
    wide)."""
    hfov_deg: float = 69.0          # horizontal field of view
    max_range_m: float = 3.0        # farthest surface that still gives a usable photo
    min_range_m: float = 0.6        # closer than this is not worth counting
    max_incidence_deg: float = 55.0  # steepest viewing angle (0 = straight on)
    fov_use: float = 0.8            # share of the half field of view that counts as
                                    # covered; the rest is the overlap between photos

    def picture_width(self, distance_m):
        """Width of surface covered by one photo taken from distance_m."""
        return 2.0 * distance_m * math.tan(
            math.radians(self.fov_use * self.hfov_deg / 2.0))


@dataclass(frozen=True)
class Face:
    """One map cell on the surface of an obstacle."""
    row: int
    col: int
    north: float
    east: float
    nn: float          # unit vector pointing away from the surface, into free space
    ne: float


@dataclass(frozen=True)
class View:
    """Where to take a photo: a position and the heading the camera faces."""
    north: float
    east: float
    yaw: float


@dataclass
class Stop:
    kind: str                 # "lane" (fly along it) or "point" (go there and look)
    points: list              # [(north, east), ...] the path to fly
    views: list               # View, in flying order
    standoff_m: float = 0.0   # distance from the surface

    def length(self):
        return path_len(self.points)


@dataclass
class SurveyPlan:
    stops: list = field(default_factory=list)
    faces: list = field(default_factory=list)
    covered: int = 0                     # surface cells that some photo sees
    unreachable: list = field(default_factory=list)   # surface cells no photo can see
    flight_m: float = 0.0                # lanes plus transits

    @property
    def fraction(self):
        return self.covered / len(self.faces) if self.faces else 1.0

    @property
    def photos(self):
        return sum(len(s.views) for s in self.stops)


# ----------------------------------------------------------------------
# Small geometry helpers
# ----------------------------------------------------------------------
def bearing(dn, de):
    return math.degrees(math.atan2(de, dn)) % 360.0


def _angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def path_len(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _unit(vn, ve):
    length = math.hypot(vn, ve)
    return (vn / length, ve / length) if length > 1e-9 else (0.0, 0.0)


# ----------------------------------------------------------------------
# 1. Surfaces
# ----------------------------------------------------------------------
def find_faces(grid, radius_cells=3, min_directness=0.25):
    """Occupied cells that touch free space the lidar has seen, each with the
    direction it faces. Cells whose direction is unclear (free space all
    around, or on both sides) are left out."""
    rows, cols = grid.rows, grid.cols
    seen, odds = grid.seen, grid.log_odds

    def free(r, c):
        if not (0 <= r < rows and 0 <= c < cols):
            return False
        i = r * cols + c
        return seen[i] and odds[i] <= OCC_THRESHOLD

    faces = []
    for r, c in grid.occupied_cells():
        if not (free(r - 1, c) or free(r + 1, c) or free(r, c - 1) or free(r, c + 1)):
            continue
        sn = se = weight = 0.0
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if (dr or dc) and free(r + dr, c + dc):
                    w = 1.0 / math.hypot(dr, dc)
                    sn += dr * w
                    se += dc * w
                    weight += w
        if weight == 0.0 or math.hypot(sn, se) < min_directness * weight:
            continue
        nn, ne = _unit(sn, se)
        north, east = cell_to_point(grid, r, c)
        faces.append(Face(r, c, north, east, nn, ne))
    return faces


# ----------------------------------------------------------------------
# What a photo sees
# ----------------------------------------------------------------------
def sees(grid, camera, view, face):
    """True if a photo taken at `view` shows this surface cell well enough."""
    dn, de = face.north - view.north, face.east - view.east
    dist = math.hypot(dn, de)
    if dist < camera.min_range_m or dist > camera.max_range_m:
        return False
    if abs(_angle_diff(bearing(dn, de), view.yaw)) > camera.fov_use * camera.hfov_deg / 2.0:
        return False
    # The camera must be on the free side, and not look along the surface.
    if (-face.nn * dn - face.ne * de) / dist < math.cos(math.radians(camera.max_incidence_deg)):
        return False
    r0, c0 = grid.to_cell(view.north, view.east)
    for r, c in _bresenham(r0, c0, face.row, face.col)[1:-1]:
        if grid.is_occupied(r, c):
            return False
    return True


def _faces_by_cell(faces):
    return {(f.row, f.col): i for i, f in enumerate(faces)}


def _faces_near(grid, by_cell, north, east, radius_m):
    """Indices of surface cells within radius_m of a point."""
    r0, c0 = grid.to_cell(north, east)
    k = int(math.ceil(radius_m / grid.resolution_m)) + 1
    found = []
    for r in range(r0 - k, r0 + k + 1):
        for c in range(c0 - k, c0 + k + 1):
            i = by_cell.get((r, c))
            if i is not None:
                found.append(i)
    return found


def covered_faces(grid, camera, faces, views):
    """Set of indices of the surface cells that some photo sees."""
    by_cell = _faces_by_cell(faces)
    seen_idx = set()
    for v in views:
        for i in _faces_near(grid, by_cell, v.north, v.east, camera.max_range_m):
            if i not in seen_idx and sees(grid, camera, v, faces[i]):
                seen_idx.add(i)
    return seen_idx


# ----------------------------------------------------------------------
# 2. Lanes along straight stretches of surface
# ----------------------------------------------------------------------
def _order_cells(faces, indices, res_cells=1.5):
    """Put the cells of one connected piece of surface in walking order.
    Returns a list of runs (lists of indices)."""
    by_cell = {(faces[i].row, faces[i].col): i for i in indices}
    remaining = set(indices)

    def near(i, radius=2):
        f = faces[i]
        out = []
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                j = by_cell.get((f.row + dr, f.col + dc))
                if j is not None and j != i and j in remaining:
                    out.append(j)
        return out

    def dist(i, j):
        return math.hypot(faces[i].row - faces[j].row, faces[i].col - faces[j].col)

    runs = []
    while remaining:
        # start at an end of the piece: the cell with the fewest neighbours
        start = min(remaining, key=lambda i: (len(near(i)), faces[i].row, faces[i].col))
        run = [start]
        remaining.discard(start)
        cur = start
        while True:
            options = near(cur)
            if not options:
                break
            nxt = min(options, key=lambda j: (dist(cur, j), faces[j].row, faces[j].col))
            run.append(nxt)
            remaining.discard(nxt)
            cur = nxt
        runs.append(run)
    return runs


def _connected_pieces(faces, max_turn_deg=60.0):
    """Group neighbouring surface cells into pieces."""
    by_cell = {(f.row, f.col): i for i, f in enumerate(faces)}
    parent = list(range(len(faces)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    cos_turn = math.cos(math.radians(max_turn_deg))
    for i, f in enumerate(faces):
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                j = by_cell.get((f.row + dr, f.col + dc))
                if j is None or j <= i:
                    continue
                g = faces[j]
                if f.nn * g.nn + f.ne * g.ne >= cos_turn:
                    parent[find(i)] = find(j)
    groups = {}
    for i in range(len(faces)):
        groups.setdefault(find(i), []).append(i)
    return list(groups.values())


def _straight_runs(faces, run, max_turn_deg=30.0):
    """Split a walking-order run wherever the surface turns, so that each
    part is a straight stretch. A single odd cell does not split it."""
    cos_turn = math.cos(math.radians(max_turn_deg))
    parts, cur, mn, me = [], [], 0.0, 0.0

    def agrees(i):
        mean = _unit(mn, me)
        return faces[i].nn * mean[0] + faces[i].ne * mean[1] >= cos_turn

    k = 0
    while k < len(run):
        i = run[k]
        if not cur:
            cur, mn, me = [i], faces[i].nn, faces[i].ne
        elif agrees(i):
            cur.append(i)
            mn += faces[i].nn
            me += faces[i].ne
        elif k + 1 < len(run) and agrees(run[k + 1]):
            pass                      # one stray cell: skip it
        else:
            parts.append(cur)
            cur, mn, me = [i], faces[i].nn, faces[i].ne
        k += 1
    if cur:
        parts.append(cur)
    return parts


def _fit_line(faces, part):
    """Direction of a straight stretch of surface: the principal axis of its
    cells (exact for a straight wall, unlike an average of noisy normals).
    Returns the unit vectors along the surface (tn, te) and away from it
    (mn, me)."""
    n_mean = sum(faces[i].north for i in part) / len(part)
    e_mean = sum(faces[i].east for i in part) / len(part)
    sxx = sum((faces[i].north - n_mean) ** 2 for i in part)
    syy = sum((faces[i].east - e_mean) ** 2 for i in part)
    sxy = sum((faces[i].north - n_mean) * (faces[i].east - e_mean) for i in part)
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    tn, te = math.cos(theta), math.sin(theta)
    mn, me = -te, tn
    if mn * sum(faces[i].nn for i in part) + me * sum(faces[i].ne for i in part) < 0:
        mn, me = -mn, -me
    return tn, te, mn, me


def _with_corners(faces, by_cell, part, tn, te, mn, me, a, reach_m=1.0, along_tol_m=0.3):
    """The stretch plus the surface cells at its ends that lie on the same
    line (the corners of a row, which face diagonally and would otherwise
    be left to single viewpoints)."""
    members = set(part)
    u = [faces[i].north * tn + faces[i].east * te for i in part]
    u_lo, u_hi = min(u) - reach_m, max(u) + reach_m
    near = []
    for i in part:
        f = faces[i]
        for dr in range(-3, 4):
            for dc in range(-3, 4):
                j = by_cell.get((f.row + dr, f.col + dc))
                if j is not None and j not in members:
                    near.append(j)
    cos_turn = math.cos(math.radians(60.0))
    for j in set(near):
        g = faces[j]
        if abs(g.north * mn + g.east * me - a) > along_tol_m:
            continue
        if not (u_lo <= g.north * tn + g.east * te <= u_hi):
            continue
        if g.nn * mn + g.ne * me >= cos_turn:
            members.add(j)
    return list(members)


def _lane_candidates(grid, camera, faces, part, is_free, preferred_m, step_m, by_cell):
    """Lane(s) in front of one straight stretch: the best stand-off distance
    among a few, as photo positions every picture width."""
    res = grid.resolution_m
    tn, te, mn, me = _fit_line(faces, part)
    a = sorted(faces[i].north * mn + faces[i].east * me for i in part)
    a = a[len(a) // 2]                                  # median distance along the normal
    part = _with_corners(faces, by_cell, part, tn, te, mn, me, a)
    u = [faces[i].north * tn + faces[i].east * te for i in part]
    u0, u1 = min(u) - res / 2.0, max(u) + res / 2.0
    length = u1 - u0
    yaw = bearing(-mn, -me)

    best = None
    d = preferred_m
    while d <= camera.max_range_m - 0.25 + 1e-9:
        width = camera.picture_width(d)
        n_photos = max(1, int(math.ceil(length / width - 1e-9)))
        views = []
        for k in range(n_photos):
            uk = u0 + length * (k + 0.5) / n_photos
            views.append(View(tn * uk + mn * (a + d), te * uk + me * (a + d), yaw))
        free_flags = [is_free(v.north, v.east) for v in views]
        share = sum(free_flags) / len(views)
        if best is None or share > best[0] + 1e-9:
            best = (share, d, views, free_flags)
        if share >= 0.999:
            break
        d += step_m
    if best is None or best[0] < 0.5:
        return []
    _, d, views, flags = best

    # pieces of consecutive free photo positions with a free line between them
    pieces, cur = [], []
    for v, ok in zip(views, flags):
        if not ok:
            if cur:
                pieces.append(cur)
            cur = []
            continue
        if cur and not _line_free(cur[-1], v, is_free):
            pieces.append(cur)
            cur = []
        cur.append(v)
    if cur:
        pieces.append(cur)
    stops = []
    for piece in pieces:
        if len(piece) >= 2:
            stops.append(Stop("lane", [(piece[0].north, piece[0].east),
                                       (piece[-1].north, piece[-1].east)], piece, d))
        else:
            stops.append(Stop("point", [(piece[0].north, piece[0].east)], piece, d))
    return stops


def _line_free(a, b, is_free, step=0.25):
    length = math.hypot(b.north - a.north, b.east - a.east)
    n = max(1, int(length / step))
    return all(is_free(a.north + (b.north - a.north) * k / n,
                       a.east + (b.east - a.east) * k / n) for k in range(n + 1))


# ----------------------------------------------------------------------
# 3. Filling the gaps
# ----------------------------------------------------------------------
def _fill_gaps(grid, camera, faces, covered, is_free, step_m=0.25, limit=80):
    """Single viewpoints for the surface cells nothing else sees (greedy:
    always the viewpoint that shows the most still-unseen cells)."""
    by_cell = _faces_by_cell(faces)
    todo = set(range(len(faces))) - covered
    candidates = {}
    for i in todo:
        f = faces[i]
        d = max(1.0, camera.min_range_m + 0.4)
        while d <= camera.max_range_m - 0.1:
            n, e = f.north + f.nn * d, f.east + f.ne * d
            if is_free(n, e):
                yaw = bearing(-f.nn, -f.ne)
                key = (round(n / grid.resolution_m), round(e / grid.resolution_m), round(yaw / 15.0))
                candidates.setdefault(key, View(n, e, yaw))
            d += step_m
    cover_of = {}
    for key, v in candidates.items():
        seen_here = {i for i in _faces_near(grid, by_cell, v.north, v.east, camera.max_range_m)
                     if i in todo and sees(grid, camera, v, faces[i])}
        if seen_here:
            cover_of[key] = seen_here

    chosen = []
    while todo and cover_of and len(chosen) < limit:
        key = max(cover_of, key=lambda k: (len(cover_of[k] & todo), -k[0], -k[1], -k[2]))
        gain = cover_of[key] & todo
        if not gain:
            break
        v = candidates[key]
        chosen.append(Stop("point", [(v.north, v.east)], [v], 0.0))
        todo -= gain
        del cover_of[key]
    return chosen, todo


# ----------------------------------------------------------------------
# 4. Order
# ----------------------------------------------------------------------
def _euclid(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def order_stops(stops, start, dist=_euclid, shortlist=6):
    """Nearest-first order. `dist(a, b)` is the distance to get from a to b
    (pass a function that asks the path planner for the real thing: the
    `shortlist` nearest stops by straight line are then compared by it).
    Each lane is entered at the end that is closer. Returns (stops, metres)."""
    left = list(stops)
    out, total, here = [], 0.0, tuple(start)
    while left:
        near = sorted(left, key=lambda s: min(_euclid(here, p) for p in (s.points[0], s.points[-1])))
        best = None
        for s in near[:shortlist]:
            for forward in (True, False) if s.kind == "lane" else (True,):
                entry = s.points[0] if forward else s.points[-1]
                cost = dist(here, entry)
                if cost is None:
                    continue
                if best is None or cost < best[0]:
                    best = (cost, s, forward)
        if best is None:                        # nothing reachable: take the nearest
            s, forward, cost = near[0], True, _euclid(here, near[0].points[0])
        else:
            cost, s, forward = best
        left.remove(s)
        if not forward:
            s = Stop(s.kind, list(reversed(s.points)), list(reversed(s.views)), s.standoff_m)
        out.append(s)
        total += cost + s.length()
        here = s.points[-1]
    return out, total


# ----------------------------------------------------------------------
# Putting it together
# ----------------------------------------------------------------------
def _merge_lanes(stops, is_free, max_gap_m=2.0, min_spacing_m=0.75):
    """Join lanes that lie on the same line with the same heading (a corner
    piece beside its wall's lane, or a lane split by a small gap) into one,
    when the whole joined line is free to fly."""
    lanes = [s for s in stops if s.kind == "lane"]
    others = [s for s in stops if s.kind != "lane"]
    groups = []
    for st in lanes:
        yaw = st.views[0].yaw
        ln, le = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        line = st.points[0][0] * ln + st.points[0][1] * le
        for g in groups:
            if abs(_angle_diff(g["yaw"], yaw)) <= 5.0 and abs(g["line"] - line) <= 0.15:
                g["stops"].append(st)
                break
        else:
            groups.append({"yaw": yaw, "line": line, "look": (ln, le), "stops": [st]})
    merged = []
    for g in groups:
        ln, le = g["look"]
        along = lambda v: -le * v.north + ln * v.east
        items = sorted(g["stops"], key=lambda st: min(along(v) for v in st.views))
        chain = [items[0]]
        for st in items[1:]:
            lo = min(along(v) for v in st.views)
            hi = max(along(v) for v in chain[-1].views)
            ends = (chain[-1].views[0], chain[-1].views[-1], st.views[0], st.views[-1])
            if lo - hi <= max_gap_m and _line_free(
                    min(ends, key=along), max(ends, key=along), is_free):
                chain.append(st)
            else:
                merged.append(_join(chain, along, min_spacing_m))
                chain = [st]
        merged.append(_join(chain, along, min_spacing_m))
    return others + merged


def _join(chain, along, min_spacing_m):
    if len(chain) == 1:
        return chain[0]
    kept = []
    for v in (v for st in sorted(chain, key=lambda st: -len(st.views)) for v in st.views):
        if all(abs(along(v) - along(k)) >= min_spacing_m for k in kept):
            kept.append(v)
    kept.sort(key=along)
    # keep the direction of the longest lane's travel
    lead = max(chain, key=lambda st: len(st.views))
    a0, a1 = along(lead.views[0]), along(lead.views[-1])
    if a1 < a0:
        kept.reverse()
    pts = [(kept[0].north, kept[0].east), (kept[-1].north, kept[-1].east)]
    return Stop("lane", pts, kept, lead.standoff_m)


def _trim_to_needed(grid, camera, stops, left):
    """Keep only the part of each stop that still shows unseen surface: a
    lane is cut to the stretch between its first and last useful photo."""
    out = []
    for st in stops:
        useful = [k for k, v in enumerate(st.views)
                  if covered_faces(grid, camera, left, [v])]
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


def plan_survey(grid, is_free, camera=None, start=(0.0, 0.0), dist=_euclid,
                preferred_standoff_m=1.5, standoff_step_m=0.25, min_lane_cells=3,
                done_views=()):
    """Plan a survey of every obstacle surface on the map.

    is_free(north, east): True where the drone may fly (the planner's own
    safety margin). dist: see order_stops.
    done_views: photos already taken; only stops that still show some
    surface not seen by them are kept (to revisit what a flight missed).
    """
    camera = camera or Camera()
    faces = find_faces(grid)
    plan = SurveyPlan(faces=faces)
    if not faces:
        return plan

    by_cell = {(f.row, f.col): i for i, f in enumerate(faces)}
    stops = []
    for piece in _connected_pieces(faces):
        if len(piece) < min_lane_cells:
            continue
        for run in _order_cells(faces, piece):
            for part in _straight_runs(faces, run):
                if len(part) >= min_lane_cells:
                    stops += _lane_candidates(grid, camera, faces, part, is_free,
                                              preferred_standoff_m, standoff_step_m, by_cell)

    stops = _merge_lanes(stops, is_free)
    views = [v for s in stops for v in s.views]
    covered = covered_faces(grid, camera, faces, views)
    extra, left = _fill_gaps(grid, camera, faces, covered, is_free)
    stops += extra
    covered = covered_faces(grid, camera, faces, [v for s in stops for v in s.views])

    if done_views:
        done = covered_faces(grid, camera, faces, list(done_views))
        left = [f for i, f in enumerate(faces) if i not in done]
        stops = _trim_to_needed(grid, camera, stops, left)
        covered = covered | done
    plan.stops, plan.flight_m = order_stops(stops, start, dist)
    plan.covered = len(covered)
    plan.unreachable = [faces[i] for i in sorted(set(range(len(faces))) - covered)]
    return plan


# ----------------------------------------------------------------------
# A picture and a summary, for checking a plan before flying it
# ----------------------------------------------------------------------
def render_plan(grid, margin_m, plan, start=None):
    """1 character = 1 m, north up. # obstacle, + safety margin, . free,
    (blank) unknown. Lanes are drawn with their stop number (0-9, then a-z),
    single viewpoints with 'o', and S marks the start."""
    block = max(1, round(1.0 / grid.resolution_m))
    inflated = grid.inflated(margin_m)
    n_rows = (grid.rows + block - 1) // block
    n_cols = (grid.cols + block - 1) // block
    canvas = [[" "] * n_cols for _ in range(n_rows)]
    for br in range(n_rows):
        for bc in range(n_cols):
            occ = inf = sn = False
            for r in range(br * block, min((br + 1) * block, grid.rows)):
                for c in range(bc * block, min((bc + 1) * block, grid.cols)):
                    i = r * grid.cols + c
                    if grid.log_odds[i] > OCC_THRESHOLD:
                        occ = True
                    elif (r, c) in inflated:
                        inf = True
                    elif grid.seen[i]:
                        sn = True
            canvas[br][bc] = "#" if occ else "+" if inf else "." if sn else " "

    def mark(n, e, ch):
        r, c = grid.to_cell(n, e)
        if grid.in_grid(r, c):
            canvas[r // block][c // block] = ch

    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    for k, s in enumerate(plan.stops):
        if s.kind == "lane":
            a, b = s.points[0], s.points[-1]
            n = max(1, int(_euclid(a, b) / 0.25))
            for j in range(n + 1):
                mark(a[0] + (b[0] - a[0]) * j / n, a[1] + (b[1] - a[1]) * j / n, digits[k % 36])
        else:
            mark(s.points[0][0], s.points[0][1], "o")
    if start:
        mark(start[0], start[1], "S")
    lines = []
    for br in range(n_rows - 1, -1, -1):
        north = grid.min_north_m + br * block * grid.resolution_m
        lines.append(f"{north:5.0f} |" + "".join(canvas[br]))
    lines.append("      +" + "-" * n_cols)
    axis = [" "] * n_cols
    for bc in range(0, n_cols, 5):
        for j, ch in enumerate(f"{grid.min_east_m + bc * block * grid.resolution_m:.0f}"):
            if bc + j < n_cols:
                axis[bc + j] = ch
    lines.append("       " + "".join(axis) + "   (east, m)")
    return "\n".join(lines)


def summary(plan):
    lanes = [s for s in plan.stops if s.kind == "lane"]
    points = [s for s in plan.stops if s.kind == "point"]
    return (
        f"{len(lanes)} lane(s) ({sum(s.length() for s in lanes):.0f} m), "
        f"{len(points)} single viewpoint(s), {plan.photos} photo position(s); "
        f"about {plan.flight_m:.0f} m of flying including transits; "
        f"{100 * plan.fraction:.0f}% of {len(plan.faces)} surface cells seen"
        + (f", {len(plan.unreachable)} cell(s) cannot be photographed" if plan.unreachable else "")
    )
