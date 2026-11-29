"""Flying a survey: plan lanes along every surface on the saved map, fly them
slowly sideways to the surface, and record where each photo was taken.

No camera is driven here. Every photo position is written to a CSV (and
passed to `on_photo`, if given), which is where a camera hooks in."""

import csv
import math
import time

from path_planning import Point2D

from .constants import LANE_SPEED_M_S
from .flight import angle_diff
from .navigator import wait_still
from .area_plan import DownCamera, covered_ground, plan_area
from .survey_plan import Camera, View, bearing, covered_faces, plan_survey, summary

PHOTO_COLUMNS = ["photo", "stop", "time", "north", "east", "alt", "heading",
                 "plan_north", "plan_east", "plan_yaw"]
FACE_TOLERANCE_DEG = 10.0
MAX_STOP_FAILURES = 3
STOP_REACH_M = 0.3        # how close to a planned photo position counts as there
MAX_REVISITS = 2          # extra passes over surfaces that were missed
REVISIT_BELOW = 0.97      # fraction photographed that needs no extra pass


class Surveyor:
    def __init__(self, nav, args, photo_file, on_photo=None, camera=None,
                 mode="area"):
        # mode "area": lanes over the whole flight area, camera looking down.
        # mode "walls": lanes along obstacle surfaces, camera looking sideways.
        self.mode = mode
        self.nav, self.args = nav, args
        self.photo_file = photo_file
        self.on_photo = on_photo
        self.camera = camera or (DownCamera() if mode == "area" else Camera())
        self.photos = []          # one dict per photo taken
        self.plan = None
        self.faces = []
        self._writer = None
        self._file = None

    # ---- photos --------------------------------------------------------
    def _take(self, stop_index, view):
        tr = self.nav.tracker
        row = {"photo": len(self.photos) + 1, "stop": stop_index,
               "time": time.strftime("%H:%M:%S"),
               "north": tr.north, "east": tr.east, "alt": -tr.down,
               "heading": tr.heading, "plan_north": view.north,
               "plan_east": view.east, "plan_yaw": view.yaw}
        self.photos.append(row)
        if self._writer is not None:
            self._writer.writerow([row[c] for c in PHOTO_COLUMNS])
            self._file.flush()
        if self.on_photo is not None:
            self.on_photo(row)

    # ---- helpers -------------------------------------------------------
    def _is_free_fn(self):
        planner, grid = self.nav.svc.planner, self.nav.grid

        def is_free(north, east):
            row, col = grid.to_cell(north, east)
            if not grid.in_grid(row, col):
                return False
            if self.mode != "area" and not grid.seen[grid._idx(row, col)]:
                return False            # wall lanes only run over mapped floor
            return planner.is_point_free(Point2D(north, east))
        return is_free

    async def _face(self, yaw):
        """Turn on the spot to the given heading and come to rest."""
        nav = self.nav
        nav.state = "turning"
        nav.yaw_target = yaw % 360.0
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            nav._check()
            north, east, heading = nav.tracker.pose()
            nav.ctrl.set_target_map(nav.tracker, north, east, nav.yaw_target)
            if (abs(angle_diff(nav.yaw_target, heading)) < FACE_TOLERANCE_DEG
                    and nav.tracker.speed < 0.2):
                return True
            await _sleep(0.1)
        return False

    async def _fly_lane(self, stop_index, stop):
        views = stop.views
        a, b = views[0], views[-1]
        length = math.hypot(b.north - a.north, b.east - a.east)
        if length < 0.1:
            return "reached"
        un, ue = (b.north - a.north) / length, (b.east - a.east) / length
        pending = list(views[1:])          # the first photo is taken at the start

        def tick(north, east, heading):
            if not pending:
                return
            v = pending[0]
            along = (north - v.north) * un + (east - v.east) * ue
            across = abs(-(north - v.north) * ue + (east - v.east) * un)
            if (along >= -0.15 and across <= 0.8
                    and abs(angle_diff(v.yaw, heading)) <= 15.0):
                pending.pop(0)
                self._take(stop_index, v)

        result = await self.nav.fly_target(
            stop_index, len(self.plan.stops), Point2D(b.north, b.east), True,
            speed=(None if self.mode == "area" else LANE_SPEED_M_S),   # area: --speed
            yaw=a.yaw, on_tick=tick)
        if result == "reached":
            await wait_still(self.nav.tracker)
            while pending:                 # anything not caught on the way
                self._take(stop_index, pending.pop(0))
        return result

    # ---- the survey ----------------------------------------------------
    async def run(self):
        nav = self.nav
        svc = nav.svc
        nav.stats.t0 = time.monotonic()
        north, east, _ = nav.tracker.pose()
        home = Point2D(north, east)

        self.plan = self._make_plan((north, east))
        plan = self.plan
        self.faces = plan.faces
        if not plan.faces:
            if self.mode == "area":
                print("\nNothing to survey: no ground inside the flight area.")
            else:
                print("\nNothing to survey: the map has no obstacle surfaces. "
                      "Run --explore first so the drone has a map to work from.")
            return False
        print("\n" + self._summary(plan))
        if plan.unreachable:
            print(f"({len(plan.unreachable)} surface cell(s) cannot be "
                  "photographed from any free position and will be missed.)")

        try:
            self.photo_file.parent.mkdir(parents=True, exist_ok=True)
            self._file = open(self.photo_file, "w", newline="")
            self._writer = csv.writer(self._file)
            self._writer.writerow(PHOTO_COLUMNS)
        except OSError as error:
            print(f"(Photo log not started: {error})")
            self._writer = None

        skipped = 0
        try:
            for round_no in range(1 + MAX_REVISITS):
                skipped += await self._fly_plan(self.plan, round_no)
                frac = self._actual_fraction()
                if round_no >= MAX_REVISITS or frac >= REVISIT_BELOW:
                    break
                print(f"\nOnly {100 * frac:.0f}% of the surface was photographed; "
                      "planning another pass over what was missed.")
                north, east, _ = nav.tracker.pose()
                again = self._make_plan((north, east), self._actual_views())
                if not again.stops:
                    break
                self.plan = again
                print(self._summary(again))
        finally:
            if self._file is not None:
                self._file.close()

        print("\nReturning to the start...")
        result = await nav.fly_target(0, 0, home, True)
        if result == "reached":
            await wait_still(nav.tracker)
        self._report(skipped)
        return result == "reached"

    def _make_plan(self, start, done_views=()):
        """Plan (under the map lock) with the mode's planner."""
        nav = self.nav
        with nav.svc.lock:
            if self.mode == "area":
                cfg = nav.svc.planner.config
                bounds = (cfg.min_north_m, cfg.max_north_m,
                          cfg.min_east_m, cfg.max_east_m)
                return plan_area(nav.grid, self._is_free_fn(), bounds,
                                 self.args.altitude, self.camera, start=start,
                                 done_views=done_views)
            return plan_survey(nav.grid, self._is_free_fn(), start=start,
                               done_views=done_views)

    def _covered(self, views):
        """Indices of the surface cells / ground points the photos show."""
        if self.mode == "area":                 # points only: no map access
            return covered_ground(self.camera, self.args.altitude,
                                  self.faces, views)
        with self.nav.svc.lock:
            return covered_faces(self.nav.grid, self.camera, self.faces, views)

    def _summary(self, plan):
        if self.mode != "area":
            return summary(plan)
        lanes = [s for s in plan.stops if s.kind == "lane"]
        return (f"Area survey at {self.args.altitude:g} m: {len(lanes)} lane(s), "
                f"{len(plan.stops) - len(lanes)} fill-in point(s), "
                f"{plan.photos} photo position(s), about {plan.flight_m:.0f} m of "
                f"flying; {100 * plan.fraction:.0f}% of the ground covered.")

    def _actual_views(self):
        return [View(p["north"], p["east"], p["heading"]) for p in self.photos]

    def _actual_fraction(self):
        seen = self._covered(self._actual_views())
        return len(seen) / len(self.faces) if self.faces else 1.0

    async def _fly_plan(self, plan, round_no):
        """Fly every stop of a plan. Returns how many were skipped."""
        nav = self.nav
        failures = skipped = 0
        for i, stop in enumerate(plan.stops, start=1):
            first = stop.views[0]
            print(f"\n=== Stop {i}/{len(plan.stops)}: {stop.kind}, "
                  f"{len(stop.views)} photo(s), facing {first.yaw:.0f} deg ===")
            result = await nav.fly_target(
                i, len(plan.stops), Point2D(first.north, first.east), True,
                reach=STOP_REACH_M)
            if result == "reached" and not await self._face(first.yaw):
                print("  Could not turn to the photo heading; skipping.")
                result = "failed"
            if result != "reached":
                skipped += 1
                failures = failures + 1 if result == "failed" else failures
                print(f"Stop {i} skipped ({result}).")
                if failures >= MAX_STOP_FAILURES:
                    print("Too many stops failed in a row; ending this pass.")
                    break
                continue
            failures = 0
            self._take(i, first)
            if stop.kind == "lane":
                result = await self._fly_lane(i, stop)
                if result != "reached":
                    skipped += 1
                    print(f"Lane {i} not finished ({result}).")
        return skipped

    def _report(self, skipped):
        plan = self.plan
        views = self._actual_views()
        seen = self._covered(views)
        frac = len(seen) / len(self.faces) if self.faces else 1.0
        print(f"\nSurvey done: {len(self.photos)} photo(s) taken, "
              f"{100 * frac:.0f}% of the {len(self.faces)} "
              f"{'ground points' if self.mode == 'area' else 'surface cells'} seen "
              f"from where the photos were actually taken"
              + (f"; {skipped} stop(s) skipped" if skipped else "") + ".")
        print(f"Photo positions: {self.photo_file}")


async def _sleep(seconds):
    import asyncio
    await asyncio.sleep(seconds)
