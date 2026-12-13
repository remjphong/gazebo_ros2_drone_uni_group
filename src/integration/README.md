# Drone Farm 5 ha - Integration Guide

Tài liệu này tổng hợp SHA các module và hướng dẫn chạy tích hợp hệ thống.

## 1. Danh sách SHA các nhánh
- **Module A (Quỳnh):** `ad61005` (nhánh `A-quynh`) - Đã cập nhật chính sách năng lượng và test S02.
- **Module B (Phong):** `f212135d73e9e9e8ba676f0c81aad23de6a4f85c` (nhánh `B-phong`)
- **Module C (Ngô):** `8bdc64ad76fc170768cf97ddadbebd01f4646965` (nhánh `ngo`)
- **Module D (Khánh):** (Chờ Khánh cập nhật SHA node CV)

## 2. Môi trường chạy
- Hệ điều hành: Ubuntu 24.04 (WSL2)
- ROS 2: Jazzy (File gốc yêu cầu Lyrical, đã ghi chú fallback)
- Mô phỏng: Gazebo Sim / PX4 SITL

## 3. Lệnh Build
Từ thư mục `~/drone_ws`:
```bash
colcon build --symlink-install
source install/setup.bash
