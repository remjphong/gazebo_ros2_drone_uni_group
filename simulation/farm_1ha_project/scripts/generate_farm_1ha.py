#!/usr/bin/env python3
"""Generate lightweight 1ha (100x100m) Gazebo SDF + synced CSV/JSON configs."""

import csv
import json
from pathlib import Path

SIM = Path.home() / "drone-sim/simulation"
OLD_SDF = SIM / "farm_5ha_project/worlds/farm_5ha_project.sdf"
OUT_DIR = SIM / "farm_1ha_project"

def box_model(name, x, y, z, sx, sy, sz, rgba):
    r, g, b, a = rgba
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="{name}_collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
        <visual name="{name}_visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material>
            <ambient>{r*0.7:.3f} {g*0.7:.3f} {b*0.7:.3f} {a:.2f}</ambient>
            <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.2f}</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

def tree_model(name, x, y, trunk_h=4.0, canopy_z=5.5, canopy_r=1.6, canopy_h=3.0):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 0</pose>
      <link name="link">
        <collision name="{name}_trunk_col">
          <pose>0 0 {trunk_h/2:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>0.35</radius><length>{trunk_h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="{name}_trunk_vis">
          <pose>0 0 {trunk_h/2:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>0.35</radius><length>{trunk_h:.3f}</length></cylinder></geometry>
          <material><ambient>0.30 0.20 0.10 1</ambient><diffuse>0.42 0.28 0.14 1</diffuse></material>
        </visual>
        <collision name="{name}_canopy_col">
          <pose>0 0 {canopy_z:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{canopy_r:.3f}</radius><length>{canopy_h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="{name}_canopy_vis">
          <pose>0 0 {canopy_z:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{canopy_r:.3f}</radius><length>{canopy_h:.3f}</length></cylinder></geometry>
          <material><ambient>0.10 0.30 0.10 1</ambient><diffuse>0.14 0.42 0.14 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

def crop_plot_model(name, x, y, cls):
    # Healthy: green, Mild: yellow-green, Severe: bright orange-red/yellow for HSV detection
    if cls == "severe":
        rgba = (0.92, 0.28, 0.05, 1.0)
    elif cls == "mild":
        rgba = (0.88, 0.78, 0.10, 1.0)
    else:
        rgba = (0.16, 0.48, 0.18, 1.0)
    r, g, b, a = rgba
    rows_xml = []
    for i, dx in enumerate((-3.0, 0.0, 3.0)):
        rows_xml.append(f"""        <collision name="crop_row_{i}_collision">
          <pose>{dx:.2f} 0 0.425 0 0 0</pose>
          <geometry><box><size>1.80 9.00 0.85</size></box></geometry>
        </collision>
        <visual name="crop_row_{i}_visual">
          <pose>{dx:.2f} 0 0.425 0 0 0</pose>
          <geometry><box><size>1.80 9.00 0.85</size></box></geometry>
          <material>
            <ambient>{r*0.75:.3f} {g*0.75:.3f} {b*0.75:.3f} {a:.2f}</ambient>
            <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.2f}</diffuse>
          </material>
        </visual>""")
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 0</pose>
      <link name="link">
{chr(10).join(rows_xml)}
      </link>
    </model>
"""

def main():
    old_text = OLD_SDF.read_text(encoding="utf-8")
    marker = '<model name="surrounding_land">'
    idx = old_text.find(marker)
    assert idx != -1, "Khong tim thay surrounding_land trong farm_5ha_project.sdf"
    header = old_text[:idx].replace('name="farm_5ha_project"', 'name="farm_1ha_project"')

    models = []
    collision_rows = []
    crop_rows = []

    # 1. Dat nen & thua ruong dung 1 ha (100m x 100m, [-50, 50])
    models.append(box_model("surrounding_land", 0.0, 0.0, -0.55, 220.0, 220.0, 0.9, (0.42, 0.36, 0.28, 1.0)))
    collision_rows.append(("surrounding_land", "surrounding_land_collision", "box", 0.0, 0.0, -0.55, 220.0, 220.0, 0.9))

    models.append(box_model("parcel_exactly_1ha", 0.0, 0.0, -0.05, 100.0, 100.0, 0.1, (0.32, 0.25, 0.18, 1.0)))
    collision_rows.append(("parcel_exactly_1ha", "parcel_exactly_1ha_collision", "box", 0.0, 0.0, -0.05, 100.0, 100.0, 0.1))

    # 2. 2 bai dap (main_pad & east_pad)
    models.append(box_model("helipad_main", 0.0, -56.0, 0.05, 4.0, 4.0, 0.1, (0.75, 0.75, 0.75, 1.0)))
    models.append(box_model("helipad_east", 56.0, -40.0, 0.05, 4.0, 4.0, 0.1, (0.75, 0.75, 0.75, 1.0)))

    # 3. 10x10 o cay trong (100 o, moi o 10x10m) + 5 cum benh nang + 5 cum benh nhe
    severe_cells = {(1, 7), (3, 2), (5, 5), (7, 8), (8, 1)}
    mild_cells = {(1, 3), (2, 8), (4, 6), (6, 2), (8, 6)}

    for r in range(10):
        for c in range(10):
            x = -45.0 + c * 10.0
            y = -45.0 + r * 10.0
            if (r, c) in severe_cells:
                cls = "severe"
            elif (r, c) in mild_cells:
                cls = "mild"
            else:
                cls = "healthy"
            cid = f"crop_{cls}_r{r:02d}_c{c:02d}"
            models.append(crop_plot_model(cid, x, y, cls))
            crop_rows.append((cid, cls, x, y, 0.0))
            for i, dx in enumerate((-3.0, 0.0, 3.0)):
                collision_rows.append((cid, f"crop_row_{i}_collision", "box", x + dx, y, 0.425, 1.8, 9.0, 0.85))

    # 4. Vat can tinh DA BIET (co trong ca SDF & collision_geometry.csv -> A* ne ngay tu dau)
    static_obstacles = [
        ("farm_warehouse", -44.0, -45.0, 3.0, 6.0, 5.0, 6.0, (0.68, 0.66, 0.62, 1.0)),
        ("water_tower", 44.0, 44.0, 4.0, 4.0, 4.0, 8.0, (0.55, 0.62, 0.70, 1.0)),
        ("utility_pole_west", -49.0, 0.0, 3.5, 1.2, 1.2, 7.0, (0.50, 0.50, 0.52, 1.0)),
        ("utility_pole_east", 49.0, 0.0, 3.5, 1.2, 1.2, 7.0, (0.50, 0.50, 0.52, 1.0)),
    ]
    for name, x, y, z, sx, sy, sz, rgba in static_obstacles:
        models.append(box_model(name, x, y, z, sx, sy, sz, rgba))
        collision_rows.append((name, f"{name}_collision", "box", x, y, z, sx, sy, sz))

    # 5. Vat can phat sinh CHUA CO TREN BAN DO (CHI co trong SDF, KHONG ghi vao CSV -> RPLIDAR S2 quet that!)
    models.append(tree_model("unmapped_tree_se", 40.0, -37.0, trunk_h=4.0, canopy_z=5.2, canopy_r=1.6, canopy_h=3.0))
    models.append(tree_model("unmapped_tree_center", -10.0, -5.0, trunk_h=4.2, canopy_z=5.5, canopy_r=1.8, canopy_h=3.2))
    models.append(box_model("unmapped_pole_north", 15.0, 20.0, 3.5, 1.4, 1.4, 7.0, (0.85, 0.35, 0.12, 1.0)))

    sdf_content = header + "\n".join(models) + "\n  </world>\n</sdf>\n"
    (OUT_DIR / "worlds/farm_1ha_project.sdf").write_text(sdf_content, encoding="utf-8")

    with (OUT_DIR / "config/collision_geometry.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["model", "collision", "shape", "x_east_m", "y_north_m", "z_up_m", "aabb_size_x_m", "aabb_size_y_m", "aabb_size_z_m"])
        w.writerows(collision_rows)

    with (OUT_DIR / "config/crop_ground_truth.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["id", "class", "x_east_m", "y_north_m", "z_up_m"])
        w.writerows(crop_rows)

    scenarios = {
        "frame": "Gazebo world ENU metres, 1ha parcel centered at origin",
        "farm_bounds_xy": [-50, 50, -50, 50],
        "homes": {
            "main_pad": [0, -56, 0.35],
            "east_pad": [56, -40, 0.35],
        },
        "coverage": {
            "home": "main_pad",
            "roi_xy": [-40, 40, -40, 40],
            "example_world_waypoints": [
                [-35, -35, 5],
                [-35, 35, 5],
                [-15, 35, 5],
                [-15, -35, 5],
                [5, -35, 5],
                [5, 35, 5],
                [25, 35, 5],
                [25, -35, 5],
            ],
        },
        "approach": {
            "home": "east_pad",
            "target_id": "crop_severe_r01_c07",
            "target_world_xyz": [25, -35, 0],
            "observation_world_xyz": [25, -35, 5],
        },
        "detour": {
            "home": "east_pad",
            "start_world_xyz": [52, -37, 5],
            "goal_world_xyz": [25, -35, 5],
            "reference_world_waypoints": [
                [52, -37, 5],
                [40, -30, 5],
                [25, -35, 5],
            ],
            "obstacle": "unmapped_tree_se",
        },
        "no_path": {
            "restricted_roi_xy": [-48, -40, -48, -42],
            "obstacle": "farm_warehouse",
            "start_world_xyz": [-47, -45, 5],
            "goal_world_xyz": [-41, -45, 5],
            "expected": "no route in the bounded workspace",
        },
        "reference_topics": {
            "lidar": "/world/farm_1ha_project/model/x500_farm_agri_0/link/link/sensor/lidar_2d_v2/scan",
            "rgb": "/x500_farm_agri/d435i/image",
            "depth": "/x500_farm_agri/d435i/depth_image",
        },
    }
    (OUT_DIR / "config/scenarios.json").write_text(json.dumps(scenarios, indent=2), encoding="utf-8")
    print(f"Generated 1ha SDF ({len(sdf_content.splitlines())} lines), {len(crop_rows)} crop plots, {len(collision_rows)} collision entries.")

if __name__ == "__main__":
    main()
