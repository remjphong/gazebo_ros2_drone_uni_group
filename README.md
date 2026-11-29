# Drone Farm Simulation

A PX4 SITL + Gazebo crop-field drone that flies using only its 2D lidar. It
builds an obstacle map as it flies, plans paths around obstacles, remembers the
map between runs, and can explore an unknown field by itself.

The scanning of crops (insects, diseases) with the RGB camera is a separate
piece of work; see "For the camera and detection work" below.

## Requirements

- Ubuntu
- PX4-Autopilot
- Gazebo
- Python 3 and the packages in `requirements.txt` (MAVSDK gRPC, PyYAML)

## Setup

Create and activate a Python virtual environment, then install the
dependencies from `requirements.txt`.

## Simulation

The project uses a custom PX4/Gazebo drone equipped with a 2D LiDAR
and an RGB camera for obstacle detection and crop inspection.

For details on the custom model, PX4 airframe registration, sensor
topics, and camera verification, see
[Custom PX4/Gazebo Drone: 2D LiDAR + RGB Camera](docs/custom_px4_gazebo_drone.md).

Start PX4 SITL and Gazebo with the project's world:

```bash
cd ~/PX4-Autopilot
PX4_GZ_WORLD=obstacle_course make px4_sitl gz_x500_lidar_rgb     # lidar + camera
PX4_GZ_WORLD=obstacle_course make px4_sitl gz_x500_lidar_2d      # lidar only
```

## Project structure

```
config/mission.yaml            flight area, safety margin, targets, connection address
docs/                          notes, e.g. the custom drone model
scripts/
  online_navigation.py         entry point: run this
  lidar_navigation/            the navigation code (table below)
  analyze_flight_log.py        explains height sags from the flight log
  lidar_scan.py                reads and parses Gazebo lidar scans
  lidar_to_map.py              connects to PX4, GPS <-> local north/east offsets
  occupancy_grid.py            the occupancy grid (obstacle map)
  path_planning.py             A* planner on the grid
  plan_route.py                loads mission.yaml and builds the planner
  plan_from_lidar.py           helpers that turn scans into rays and targets
  yaw_test.py                  manual test of turning in flight
  test_connection.py           checks the connection to PX4
requirements.txt               Python dependencies
```

`scripts/lidar_navigation/`:

| Module | What it does |
|---|---|
| `flight.py` | Drone helpers, pose tracking, the setpoint controller |
| `lidar.py` | The Gazebo lidar stream |
| `mapping.py` | Map saving and loading, wall-erosion grid, background mapper |
| `paths.py` | Path geometry and speed planning (slow down before turns) |
| `exploration.py` | Finding the edges of what has been seen (frontiers) |
| `navigator.py` | Flying to targets and exploring (`Navigator`) |
| `area_plan.py` | Plans an area survey for a downward-looking camera: lanes over the whole flight area (no flying) |
| `survey_plan.py` | Plans a wall survey for a sideways-looking camera: lanes along obstacle surfaces (no flying) |
| `survey.py` | Flies either survey and logs each photo position |
| `mission.py` | Takeoff, running a flight, landing |
| `reporting.py` | The timing summary and the CSV flight log |
| `cli.py` | Command-line options |

## Run

With the simulator up and no other MAVSDK script running:

```bash
python3 scripts/online_navigation.py --explore       # explore the field, then return home
python3 scripts/online_navigation.py --survey        # photo survey over the whole flight area (downward camera)
python3 scripts/online_navigation.py --survey walls  # lanes along obstacle surfaces (sideways camera; needs a saved map)
python3 scripts/online_navigation.py --target 8,8    # fly to one point (north,east in metres)
python3 scripts/online_navigation.py                 # fly the targets in config/mission.yaml
```

`python3 scripts/online_navigation.py --help` lists every option. The defaults
are meant to be used as they are; most runs need no extra flags.

## Configuration

The navigation reads these parts of `config/mission.yaml`:

| Key | Used for |
|---|---|
| `connection.address` | where to connect to PX4 |
| `targets` | the points to fly to when no `--target` or `--explore` is given |
| `planner` | flight area (`min/max_north_m`, `min/max_east_m`), grid `resolution_m`, `safety_margin_m` |
| `obstacles` | only with `--use-file-obstacles` (normally the lidar finds obstacles itself) |

All positions are north/east offsets in metres from the drone's start point.
The flight area must match the `flight_zone` box in `obstacle_course.sdf`.
Flight speed and altitude are set with `--speed` and `--altitude`, not in the
file. The `mission:` and `safety:` sections are left over from the old waypoint
flow and are no longer used.

## Files written by a flight

- `scripts/online_map.json`: the map, saved at the end of every run and loaded
  at the start of the next. It is ignored if the start point or grid settings
  changed. Use `--no-load-map` for a fresh start.
- `scripts/flight_logs/last_flight.csv`: the flight log of the latest flight.
  It is one file, overwritten by every flight, so logs do not pile up. Copy it
  elsewhere to keep one.

- `scripts/flight_logs/survey_photos.csv`: with `--survey`, one row per photo
  (time, position, altitude, heading, and the planned position and heading).
  Overwritten by every survey.

Analyze the latest flight:

```bash
python3 scripts/analyze_flight_log.py
```

It lists sags below the target height and what was happening before them.

## Expected result

The drone connects, takes off, flies to the targets (or explores) while mapping
with the lidar, returns to the start, lands, saves the map, and prints a timing
summary.

## For the camera and detection work

This section is for whoever builds the camera and the crop detection. The
drone side (flying, avoiding obstacles, covering a field) is done; it produces
a list of photo positions. Nothing in it takes a picture or looks at one yet.
That part is yours.

### What the drone does

Run `python3 scripts/online_navigation.py --survey` with the simulator up. The
drone takes off, flies parallel lanes over the whole flight area, and passes
every planned photo position. At each one it writes a row to
`scripts/flight_logs/survey_photos.csv` and calls your code. It then plans up
to two extra passes over any ground it missed, returns to the start and lands.
The last lines it prints say how much of the ground the photos would show.

The lidar is only the safety sensor: it stops the drone from hitting
obstacles at flight height. It plays no part in what the camera sees.

### What each photo row contains

| Column | Meaning |
|---|---|
| `photo` | photo number, from 1 |
| `stop` | which lane (or extra viewpoint) it belongs to |
| `time` | wall-clock time, `HH:MM:SS` |
| `north`, `east` | where the drone was, in metres from its start point |
| `alt` | height above the start point, in metres |
| `heading` | which way the drone faced, in degrees (0 = north, 90 = east) |
| `plan_north`, `plan_east`, `plan_yaw` | where the planner wanted the photo |

To tie a detection back to the field, keep the image file name next to its
row. To work out where something in an image is on the ground, use `north`,
`east`, `alt`, `heading` and the camera's field of view.

### How to take the picture

`Surveyor` (in `scripts/lidar_navigation/survey.py`) calls
`on_photo(row)` at every photo position, with `row` a dictionary holding the
columns above. It is created in `scripts/lidar_navigation/mission.py` (search
for `Surveyor(`); pass your function as `on_photo=`.

- **Keep the function fast.** It runs inside the loop that flies the drone, so
  saving a big image there would make the drone hesitate. Put the job in a
  queue or a thread and return at once.
- The drone is moving (about 1.5 to 2 m/s, or whatever `--speed` is) when the
  picture is wanted. It does not stop for photos. If motion blur is a problem,
  lower `--speed`.

### What the planner assumes about the camera

These are set in `DownCamera` in `scripts/lidar_navigation/area_plan.py`. Change
them if the real camera differs, or lanes will be spaced wrongly.

- It looks straight down.
- The wider side of the image lies across the direction of travel.
- The heading stays fixed (north) for the whole survey, so every image has the
  same orientation and the drone flies some lanes backwards.
- The field of view is 69 degrees wide and 42 degrees tall (the current model's
  camera). One photo covers roughly `2.5 x altitude` metres across and
  `1.4 x altitude` along. Lanes overlap 30% sideways and photos 40% along a
  lane, so a drone that drifts a little still leaves no gaps.

Fly higher for fewer lanes and photos, lower for finer detail: `--altitude`
decides it. The planner works out the spacing itself.

### Other options

- `--survey walls` flies lanes along obstacle surfaces for a camera that looks
  sideways. It needs a saved map first (run `--explore`) and flies at 0.7 m/s.
- `scripts/test_area.py` checks the area planner without any simulator, and
  `scripts/test_survey.py` does the same for the wall planner.
- For a different flight area, edit `planner` in `config/mission.yaml`
  (minimum and maximum north and east, in metres from the start point). The
  survey covers exactly that box.

### Not built yet

- the camera itself, and anything that looks at the images
- a model whose camera looks down (the current one looks forward)
- resuming a survey across several batteries: today it is one flight. A large
  field (hundreds of metres across) cannot be done on one battery
- a map and settings for the large `farm_5ha` world

## Known issues

- **Height sags.** The drone sometimes loses height (up to about 0.8 m) when it
  turns while moving fast. It happens in about 3 to 4% of a flight. The
  analyzer shows when.
- **High hover thrust on the camera model.** PX4 reports a hover thrust of about
  0.8 on `x500_lidar_rgb` (the usual value is about 0.5), so the drone has little
  thrust to spare. `MPC_THR_HOVER 0.8` is set in the airframe
  `4022_gz_x500_lidar_rgb` as a stopgap. The cause has not been found; the next
  step is to read `hover_thrust_estimate` on the lidar-only model for a baseline.
- **Exploration differs from run to run.** Targets depend on what the lidar has
  already seen, so two flights are never exactly the same. Judge a change over
  at least three flights.
- **Leftover code.** `plan_route.py` and `plan_from_lidar.py` still contain old
  command-line tools that nothing uses.
- **Few automated tests.** Only the two survey planners have tests in the
  repository (`scripts/test_area.py`, `scripts/test_survey.py`). The navigation
  code itself has none yet.
