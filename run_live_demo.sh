#!/usr/bin/env bash
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-approach}"
PAD="${2:-east}"
MISSION_ID="${3:-approach-01}"
SAVE_LOGS="${SAVE_LOGS:-0}"

if [[ "$SAVE_LOGS" == "1" ]]; then
    LOG_DIR="$ROOT_DIR/runtime_logs/${MODE}_$(date +%Y%m%d_%H%M%S)"
else
    LOG_DIR="/tmp/drone_sim_latest"
    rm -rf "$LOG_DIR"
fi
mkdir -p "$LOG_DIR"

VENV_PY="$ROOT_DIR/.venv/bin/python"
[[ -x "$VENV_PY" ]] || VENV_PY="$HOME/drone-farm/.venv/bin/python"

echo "=== STARTING 5HA DRONE SIM (mode=$MODE, pad=$PAD, mission=$MISSION_ID, save_logs=$SAVE_LOGS) ==="
echo "Runtime logs: $LOG_DIR"

pkill -9 -f "px4|gz sim|mavsdk_server|s02_flight_adapter|farm_demo_hud|decision_node|navigation_node|perception_node|parameter_bridge" 2>/dev/null || true
sleep 2

set +u
source /opt/ros/lyrical/setup.bash
source "$ROOT_DIR/install/setup.bash"
set -u
export ROS_DOMAIN_ID=47

PIDS=()
cleanup() {
    echo "Stopping all simulation processes..."
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    sleep 1
    pkill -9 -f "px4|gz sim|mavsdk_server|s02_flight_adapter|farm_demo_hud|decision_node|navigation_node|perception_node|parameter_bridge" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

bash "$ROOT_DIR/simulation/farm_5ha_project/scripts/run_world.sh" fusion "$PAD" >"$LOG_DIR/px4_gazebo.log" 2>&1 &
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

MAVSDK_BIN=$("$VENV_PY" -c 'from pathlib import Path; import mavsdk_grpc; print(Path(mavsdk_grpc.__file__).resolve().parent / "bin/mavsdk_server")')
"$MAVSDK_BIN" -p 50051 --sysid 245 --compid 190 udpin://0.0.0.0:14540 >"$LOG_DIR/mavsdk_server.log" 2>&1 &
PIDS+=($!)
sleep 2

CAM_TOPIC="/world/farm_5ha_project/model/x500_lidar_cam_0/link/camera_link/sensor/camera/image"
ros2 launch integration farm_integration.launch.py mission_id:="$MISSION_ID" nav_mode:="$MODE" camera_topic:="$CAM_TOPIC" >"$LOG_DIR/ros2_nodes.log" 2>&1 &
PIDS+=($!)
sleep 2

"$VENV_PY" "$ROOT_DIR/src/integration/scripts/farm_demo_hud.py" --snapshot "$LOG_DIR/hud_snapshot.png" >"$LOG_DIR/hud.log" 2>&1 &
PIDS+=($!)

echo "[2/4] Starting S02 Flight Adapter..."
"$VENV_PY" -u "$ROOT_DIR/drone-farm/scripts/s02_flight_adapter.py" \
    --pad "$PAD" --mission-id "$MISSION_ID" --max-seconds 360 2>&1 | tee "$LOG_DIR/flight_adapter.log"
