#!/usr/bin/env bash
set -Eeuo pipefail

MODE="${1:-approach}"
PAD="${2:-east}"
MISSION_ID="${3:-approach-01}"
LOG_DIR="$HOME/drone-test-all/evidence/live_sitl/${MODE}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

echo "=== STARTING LIVE 5HA DRONE FARM DEMO (mode=$MODE, pad=$PAD, mission=$MISSION_ID) ==="
echo "Logs will be saved to: $LOG_DIR"

# 1. Clean old processes
pkill -9 -f "px4|gz sim|mavsdk_server|s02_flight_adapter|farm_demo_hud|decision_node|navigation_node|perception_node|parameter_bridge" 2>/dev/null || true
sleep 2

set +u
source /opt/ros/lyrical/setup.bash
source "$HOME/drone-test-all/install/setup.bash"
set -u
export ROS_DOMAIN_ID=47

PIDS=()
cleanup() {
    echo "Stopping all demo processes..."
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    sleep 1
    pkill -9 -f "px4|gz sim|mavsdk_server|s02_flight_adapter|farm_demo_hud|decision_node|navigation_node|perception_node|parameter_bridge" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# 2. Start Gazebo 5ha + PX4 SITL (x500_lidar_cam)
bash "$HOME/drone-test-all/simulation/farm_5ha_project/scripts/run_world.sh" fusion "$PAD" >"$LOG_DIR/px4_gazebo.log" 2>&1 &
PIDS+=($!)

echo "[1/4] Waiting for Gazebo world 'farm_5ha_project' to load..."
for i in $(seq 1 90); do
    if gz topic -l 2>/dev/null | grep -q "/world/farm_5ha_project/clock"; then
        echo "  -> Gazebo world ready!"
        break
    fi
    sleep 1
done
sleep 4

# 3. Start MAVSDK gRPC server
MAVSDK_BIN=$("$HOME/drone-farm/.venv/bin/python" -c 'from pathlib import Path; import mavsdk_grpc; print(Path(mavsdk_grpc.__file__).resolve().parent / "bin/mavsdk_server")')
"$MAVSDK_BIN" -p 50051 --sysid 245 --compid 190 udpin://0.0.0.0:14540 >"$LOG_DIR/mavsdk_server.log" 2>&1 &
PIDS+=($!)
sleep 2

# 4. Launch ROS 2 Integration Stack (Modules A, C, D + gz_bridge) + Ground Control HUD
CAM_TOPIC="/farm_5ha/reference/image"
if [[ "$MODE" == "coverage" ]]; then
    CAM_TOPIC="/world/farm_5ha_project/model/x500_lidar_cam_0/link/camera_link/sensor/camera/image"
fi
ros2 launch integration farm_integration.launch.py mission_id:="$MISSION_ID" nav_mode:="$MODE" camera_topic:="$CAM_TOPIC" >"$LOG_DIR/ros2_nodes.log" 2>&1 &
PIDS+=($!)
sleep 2

"$HOME/drone-farm/.venv/bin/python" "$HOME/drone-test-all/src/integration/scripts/farm_demo_hud.py" --snapshot "$LOG_DIR/hud_snapshot.png" >"$LOG_DIR/hud.log" 2>&1 &
PIDS+=($!)

# 5. Start Module B S02 Flight Adapter (executes live flight in foreground)
echo "[2/4] Starting S02 Flight Adapter & Live Mission..."
"$HOME/drone-farm/.venv/bin/python" -u "$HOME/drone-test-all/drone-farm/scripts/s02_flight_adapter.py" \
    --pad "$PAD" --mission-id "$MISSION_ID" --max-seconds 360 2>&1 | tee "$LOG_DIR/flight_adapter.log"
