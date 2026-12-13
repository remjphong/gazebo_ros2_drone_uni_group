# Drone Farm 5ha — Tích hợp SITL ROS 2 (A + B + C + D)

Hệ thống mô phỏng UAV phun thuốc chính xác trên nông trại 5 ha (`farm_5ha_project`) tuân thủ hợp đồng tích hợp **S02 v1**:
- **Module A (`decision_module` — Quỳnh):** Máy trạng thái FSM, chính sách năng lượng, ngưỡng `confidence >= 0.70`, điều phối tiếp cận/phun/RTL (`13/13` unit & contract tests PASS).
- **Module B (`drone-farm/scripts/s02_flight_adapter.py` & `farm_5ha_project` — Phong):** Cầu nối MAVSDK-gRPC <-> ROS 2, drone cảm biến kép `x500_lidar_cam`, world 5 ha PBR, bay thực tế đạt sai số home `0.048 m`.
- **Module C (`navigation_module` — Ngô):** Lập tuyến A* tránh vật cản ENU <-> NED, sinh 3 bộ tuyến chuẩn (`coverage`, `approach`, `no_path`) và tái lập tuyến động.
- **Module D (`perception_module` — Khánh):** Phát hiện vùng bệnh cây HSV trên camera Gazebo, ánh xạ tọa độ `crop_ground_truth.csv` sang `/perception/targets`.
- **Ground Control HUD (`src/integration/scripts/farm_demo_hud.py`):** Giao diện giám sát trực tiếp camera HSV + radar 5 ha + tiêm lỗi pin thấp (`[B]`).

## Chạy nhanh Demo Live (Gazebo + PX4 + 4 Nodes + HUD)

    bash ~/drone-test-all/run_live_demo.sh approach east approach-01

Các chế độ khác:
- Bay phủ vùng từ bãi chính: `bash ~/drone-test-all/run_live_demo.sh coverage main coverage-01`
- Khởi chạy riêng stack ROS 2: `ros2 launch integration farm_integration.launch.py`
