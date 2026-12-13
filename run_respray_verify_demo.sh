#!/usr/bin/env bash
set -Eeuo pipefail

LOG_DIR="$HOME/drone-test-all/evidence/live_sitl/respray_verify_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

echo "=== KHỞI CHẠY DEMO 5 GIAI ĐOẠN: PHUN -> HẾT PIN RTL -> BAY TIẾP -> HẬU KIỂM -> VỀ ĐÍCH ==="
pkill -9 -f "px4|gz sim|mavsdk_server|s02_flight_adapter|farm_demo_hud|decision_node|navigation_node|perception_node|parameter_bridge" 2>/dev/null || true
sleep 2

set +u
source /opt/ros/lyrical/setup.bash
source "$HOME/drone-test-all/install/setup.bash"
set -u
export ROS_DOMAIN_ID=47

PIDS=()
cleanup() {
    echo "Đang dừng toàn bộ tiến trình demo..."
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    sleep 1
    pkill -9 -f "px4|gz sim|mavsdk_server|s02_flight_adapter|farm_demo_hud|decision_node|navigation_node|perception_node|parameter_bridge" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

bash "$HOME/drone-test-all/simulation/farm_5ha_project/scripts/run_world.sh" fusion east </dev/null >/tmp/px4_gazebo_latest.log 2>&1 &
PIDS+=($!)

echo "[1/4] Đang chờ Gazebo tải nông trại 5ha..."
for i in $(seq 1 90); do
    if gz topic -l 2>/dev/null | grep -q "/world/farm_5ha_project/clock"; then
        echo "  -> Gazebo đã sẵn sàng!"
        break
    fi
    sleep 1
done
sleep 4

MAVSDK_BIN=$("$HOME/drone-farm/.venv/bin/python" -c 'from pathlib import Path; import mavsdk_grpc; print(Path(mavsdk_grpc.__file__).resolve().parent / "bin/mavsdk_server")')
"$MAVSDK_BIN" -p 50051 --sysid 245 --compid 190 udpin://0.0.0.0:14540 </dev/null >"$LOG_DIR/mavsdk_server.log" 2>&1 &
PIDS+=($!)
sleep 2

ros2 launch integration farm_integration.launch.py \
    mission_id:="respray-verify-01" \
    nav_mode:="approach" \
    verify_after_spray:=true \
    multi_target_demo:=true </dev/null >"$LOG_DIR/ros2_nodes.log" 2>&1 &
PIDS+=($!)
sleep 2

"$HOME/drone-farm/.venv/bin/python" "$HOME/drone-test-all/src/integration/scripts/farm_demo_hud.py" \
    --snapshot "$LOG_DIR/hud_snapshot.png" </dev/null >"$LOG_DIR/hud.log" 2>&1 &
PIDS+=($!)

echo "[2/4] Bắt đầu điều phối bay nhiều lượt (--multi-sortie)..."
"$HOME/drone-farm/.venv/bin/python" -u "$HOME/drone-test-all/drone-farm/scripts/s02_flight_adapter.py" \
    --pad east --mission-id "respray-verify-01" --multi-sortie --max-seconds 420 2>&1 | tee "$LOG_DIR/flight_adapter.log"
