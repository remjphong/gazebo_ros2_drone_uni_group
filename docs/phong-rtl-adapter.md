# Bàn giao của Phong cho Ngô, Khánh và Quỳnh

## Điều phối RTL trên PX4 SITL

Chạy controller với `--decision-rtl` để nhận `std_msgs/msg/String` trên `/decision/command`. Nội dung là JSON với `action: RETURN_TO_LAUNCH` và `decision_id` kiểu số nguyên không âm. Các trường khác của node điều phối được giữ tương thích. Controller mở subscription khi mission đã khởi chạy và telemetry xác nhận đang bay. Mỗi lượt nhận tối đa một lệnh RTL, kể cả khi phía phát gửi lại quyết định với ID mới.

Log ghi cùng một ID cho lệnh nhận được, kết quả gọi MAVSDK, chế độ quan sát từ PX4 và xác nhận hạ cánh/disarm. Lượt bị ngắt bằng RTL có dòng `DECISION_RTL_COMPLETE` riêng. Lượt hoàn tất đủ waypoint vẫn có `WAYPOINT_MISSION=PASS`. Kết quả lỗi hoặc timeout của RPC xuất hiện trong log và không kích hoạt gửi lại RTL. Adapter hiện hỗ trợ lệnh RTL. Các hành động khác và phản hồi ROS 2 cho node điều phối chờ giao diện được nhóm chốt.

### Thử với lệnh ROS 2 mẫu

1. Mở mô phỏng như [mục 2 của README](../README.md#2-terminal-a--khởi-động-mô-phỏng), dùng X500 ở bãi chính.
2. Ở Terminal B, dùng Python tương thích với `rclpy` của bản ROS 2 đã cài. Nạp môi trường ROS 2, đặt domain thử riêng rồi chạy nguyên khối ở [mục 3 của README](../README.md#3-terminal-b--chạy-thử-4-waypoint).

   ```bash
   source /opt/ros/lyrical/setup.bash
   export ROS_DOMAIN_ID=47
   export DECISION_RTL=1
   cd "$HOME/drone-gazebo/repo"
   ```

3. Chuẩn bị Terminal C trước khi chạy mission. Khi Terminal B in `DECISION_RTL_READY=/decision/command`, chạy lệnh dưới đây. Nạp ROS 2 và đặt cùng domain trong Terminal C.

   ```bash
   source /opt/ros/lyrical/setup.bash
   export ROS_DOMAIN_ID=47
   ros2 topic pub --once -w 1 /decision/command std_msgs/msg/String \
     "data: '{\"decision_id\": 42, \"action\": \"RETURN_TO_LAUNCH\"}'"
   ```

4. Đối chiếu các dòng sau trong `HANDOFF_LOG`. Đây là đầu ra kỳ vọng của ca thử.

   ```text
   DECISION_RTL_RECEIVED decision_id=42
   DECISION_RTL_MAVSDK decision_id=42 result=accepted
   DECISION_RTL_PX4_MODE decision_id=42 mode=RETURN_TO_LAUNCH
   DECISION_RTL_COMPLETE decision_id=42 landed=1 disarmed=1
   ```

   Chế độ RTL và các mốc hạ cánh được quan sát qua các luồng telemetry riêng. Thứ tự dòng telemetry có thể khác nhau. Khi chạy với node điều phối thật, dùng cùng domain ROS 2, dừng trình phát mẫu và lưu cả log node điều phối lẫn `mission.log`.

## Bằng chứng đã thu trên máy Phong

| Người nhận | Kết quả | Gói bằng chứng trên Ubuntu |
| --- | --- | --- |
| Ngô | Bãi đông, spawn cấu hình ENU (54, −165, 0,35) m. Pose model khi lấy mẫu xấp xỉ (54, −165, −0,003) m. PX4 home 37,410686° / −121,998269°, trường cao độ 38,20121 m. Các cờ home hợp lệ theo bản trích từ terminal. | `ngo-home-pose.tar.gz` |
| Khánh | RGB 1280 × 960 từ `/world/farm_5ha_project/model/x500_mono_cam_0/link/camera_link/sensor/camera/image`. Timestamp ảnh 39,800 s và pose thân drone 39,796 s theo đồng hồ Gazebo. | `khanh-image-pose.tar.gz` |
| Quỳnh | Node điều phối phát RTL với `decision_id=2`. PX4 vào RTL, hạ cánh, disarm và về home với sai số 0,212 m. Lượt cũ dùng dữ liệu giả lập và bộ nhận thử. | `quynh-command-response.tar.gz` |

Ba gói đã được kiểm tra đọc trên máy Phong tại `~/drone-gazebo/evidence/handoff-early/ban-giao.V03oTg/`. Số liệu trên đến từ các lượt đã ghi trên máy đó. Lượt SITL qua adapter mới cần log riêng theo quy trình bên trên. Xem thêm [hồ sơ SITL](phong-sitl-handoff.md).
