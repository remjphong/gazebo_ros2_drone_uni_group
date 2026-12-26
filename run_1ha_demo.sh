#!/usr/bin/env bash
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-approach}"
PAD="${2:-east}"
MISSION_ID="${3:-approach-1ha-01}"
MAP="${4:-${MAP:-map1}}"
SAVE_LOGS="${SAVE_LOGS:-0}"

if [[ "$SAVE_LOGS" == "1" ]]; then
    LOG_DIR="$ROOT_DIR/runtime_logs/1ha_${MODE}_$(date +%Y%m%d_%H%M%S)"
else
    LOG_DIR="/tmp/drone_sim_1ha_latest"
    rm -rf "$LOG_DIR"
fi
mkdir -p "$LOG_DIR"

VENV_PY="$ROOT_DIR/.venv/bin/python"
[[ -x "$VENV_PY" ]] || VENV_PY="$HOME/drone-farm/.venv/bin/python"

echo "=== STARTING 1HA DRONE SIM (model=x500_farm_agri, mode=$MODE, pad=$PAD, mission=$MISSION_ID, map=$MAP) ==="
echo "Runtime logs: $LOG_DIR"
echo "DISPLAY=${DISPLAY:-UNSET}"
echo "Dashboard HUD: http://localhost:8088"

pkill -9 -x px4 2>/dev/null || true
pkill -9 -f "[g]z sim|[g]z-sim|[r]uby .*gz|[m]avsdk_server|[s]02_flight_adapter|[f]arm_demo_hud|[d]ecision_node|[n]avigation_node|[p]erception_node|[p]arameter_bridge|[d]rone_dashboard" 2>/dev/null || true
sleep 2

set +u
source /opt/ros/lyrical/setup.bash
source "$ROOT_DIR/install/setup.bash"
set -u
export ROS_DOMAIN_ID=47
unset HEADLESS

PIDS=()
cleanup() {
    echo "Stopping all 1ha simulation processes..."
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    sleep 1
    pkill -9 -x px4 2>/dev/null || true
    pkill -9 -f "[g]z sim|[g]z-sim|[r]uby .*gz|[m]avsdk_server|[s]02_flight_adapter|[f]arm_demo_hud|[d]ecision_node|[n]avigation_node|[p]erception_node|[p]arameter_bridge|[d]rone_dashboard" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

bash "$ROOT_DIR/simulation/farm_1ha_project/scripts/run_world.sh" agri "$PAD" "$MAP" >"$LOG_DIR/px4_gazebo.log" 2>&1 &
PX4_RUN_PID=$!
PIDS+=("$PX4_RUN_PID")

echo "[1/4] Waiting for Gazebo world 'farm_1ha_project' to load..."
READY=0
for i in $(seq 1 90); do
    if ! kill -0 "$PX4_RUN_PID" 2>/dev/null; then
        echo "  -> LOI: run_world.sh da thoat som! 40 dong cuoi px4_gazebo.log:"
        tail -n 40 "$LOG_DIR/px4_gazebo.log" || true
        exit 1
    fi
    if gz topic -l 2>/dev/null | grep -q "/world/farm_1ha_project/clock"; then
        echo "  -> Gazebo 1ha world ready (after ${i}s)!"
        READY=1
        break
    fi
    sleep 1
done

if [[ "$READY" -ne 1 ]]; then
    echo "  -> LOI: Het 90s van chua thay /world/farm_1ha_project/clock. 40 dong cuoi px4_gazebo.log:"
    tail -n 40 "$LOG_DIR/px4_gazebo.log" || true
    exit 1
fi

sleep 4
grep -m 3 "gz_bridge" "$LOG_DIR/px4_gazebo.log" || true
echo "  -> Kich thuoc px4_gazebo.log hien tai: $(du -h "$LOG_DIR/px4_gazebo.log" | cut -f1)"

MAVSDK_BIN=$("$VENV_PY" -c 'from pathlib import Path; import mavsdk_grpc; print(Path(mavsdk_grpc.__file__).resolve().parent / "bin/mavsdk_server")')
"$MAVSDK_BIN" -p 50051 --sysid 245 --compid 190 udpin://0.0.0.0:14540 >"$LOG_DIR/mavsdk_server.log" 2>&1 &
PIDS+=($!)
sleep 2

ros2 launch integration farm_1ha.launch.py mission_id:="$MISSION_ID" nav_mode:="$MODE" >"$LOG_DIR/ros2_nodes.log" 2>&1 &
PIDS+=($!)
sleep 2

echo "[2/4] Starting S02 Flight Adapter (1ha scenarios)..."
"$VENV_PY" -u "$ROOT_DIR/drone-farm/scripts/s02_flight_adapter.py" \
    --pad "$PAD" \
    --mission-id "$MISSION_ID" \
    --scenarios "$ROOT_DIR/simulation/farm_1ha_project/config/scenarios.json" \
    --battery-percent 100 \
    --battery-mah "${BATTERY_MAH:-3000}" \
    --initial-tank-ml "$( [[ "$MODE" == "coverage" ]] && echo 0 || echo 1000 )" \
    --max-seconds 1800 2>&1 | tee "$LOG_DIR/flight_adapter.log"
