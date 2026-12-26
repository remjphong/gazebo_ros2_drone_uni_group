# Autonomous Agricultural Drone Simulation (`drone-sim`)

Mô phỏng drone nông nghiệp tự hành 2 pha trên vườn `40m × 40m` sử dụng **PX4 SITL + Gazebo Sim + ROS 2 + MAVSDK**:
- **Pha 1 (Scout):** Trinh sát trên cao, phát hiện vùng bệnh bằng RGB + D435i depth và lập bản đồ vật cản 2.5D theo độ cao (LiDAR 2D + D435i).
- **Pha 2 (Spray):** Tối ưu lộ trình TSP + A*, tự động quay về nạp thuốc/pin khi cần, phun biến thiên lưu lượng và tự thăm dò đa cao độ (luồn dưới tán `1.65m` / vượt trên tán `6.5m`) để phủ kín 100% từng vùng bệnh.

---

## 1. Yêu cầu môi trường

- **ROS 2** (kèm `colcon` và `ros_gz_bridge`)
- **Gazebo Sim** (`gz sim`)
- **Python 3** (hỗ trợ `venv`)
- **PX4-Autopilot** đã build SITL tại `~/PX4-Autopilot` (hoặc khai báo qua biến môi trường `PX4_DIR`):

```bash
# Nếu chưa build PX4 SITL
cd ~/PX4-Autopilot && make px4_sitl_default
```

---

## 2. Clone và cài đặt nhanh

```bash
# 1. Clone đúng nhánh integration-demo
git clone -b integration-demo [https://github.com/remjphong/gazebo_ros2_drone_uni_group.git](https://github.com/remjphong/gazebo_ros2_drone_uni_group.git) drone-sim
cd drone-sim

# 2. Tạo môi trường ảo Python và cài thư viện
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
deactivate

# 3. Build các gói ROS 2 (đổi <ros_distro> theo máy nếu cần, vd: lyrical / jazzy / humble)
source /opt/ros/*/setup.bash
colcon build
```

---

## 3. Chạy demo trực tiếp

```bash
cd ~/drone-sim

# Chạy kịch bản đầy đủ trên Map 1
bash run_1ha_demo.sh coverage main coverage-50m-map1 map1

# Hoặc chạy trên Map 2
bash run_1ha_demo.sh coverage main coverage-50m-map2 map2
```

> **Xử lý nhanh nếu PX4 kẹt ở bước `[B-2] Waiting for home GPS`:**
> ```bash
> rm -f ~/PX4-Autopilot/build/px4_sitl_default/rootfs/fs/{parameters.bson,parameters_backup.bson,dataman}
> ```
> Sau đó chạy lại lệnh `bash run_1ha_demo.sh ...`.

---

## 4. Cấu trúc thư mục chính

- `src/`: Các node ROS 2 (`perception_module`, `navigation_module`, `decision_module`, `integration`).
- `drone-farm/scripts/`: Bộ điều khiển bay MAVSDK (`s02_flight_adapter.py`) và giao diện giám sát (`drone_dashboard.py`).
- `simulation/`: Thế giới Gazebo (`farm_1ha_project.sdf`, `farm_1ha_map2.sdf`), model `x500_farm_agri` và script khởi chạy PX4.
- `run_1ha_demo.sh`: Script khởi chạy trọn bộ demo bằng 1 lệnh.
- `report_results/` & `runtime_logs/`: Log kết quả chạy mẫu phục vụ báo cáo.
