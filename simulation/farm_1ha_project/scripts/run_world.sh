#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
models_dir="$(cd "$root/../models" && pwd)"
px4="${PX4_DIR:-$HOME/PX4-Autopilot}"
mode="${1:-agri}"
pad="${2:-east}"
map_name="${3:-map1}"
case "$map_name" in
    map1|default) world="$root/worlds/farm_1ha_project.sdf" ;;
    map2)         world="$root/worlds/farm_1ha_map2.sdf" ;;
    *) printf 'Map phai la map1 hoac map2.\n' >&2; exit 2 ;;
esac

case "$mode" in
    view)
        export GZ_SIM_RESOURCE_PATH="${models_dir}:${px4}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
        exec gz sim -r "$world"
        ;;
    agri|fusion) sim_model=gz_x500_farm_agri ;;
    x500)        sim_model=gz_x500 ;;
    lidar)       sim_model=gz_x500_lidar_2d ;;
    *) printf 'Dung: bash run_world.sh [view|agri|x500|lidar] [main|east]\n' >&2; exit 2 ;;
esac

case "$pad" in
    main) pose="0,-56,0.35,0,0,0" ;;
    east) pose="56,-40,0.35,0,0,0" ;;
    *) printf 'Bai dap phai la main hoac east.\n' >&2; exit 2 ;;
esac

if pgrep -ax px4 >/dev/null || pgrep -f "[g]z sim|[g]z-sim-server" >/dev/null; then
    printf 'Canh bao: Con tien trinh px4 hoac gz dang chay. Hay tat truoc khi mo world moi.\n' >&2
    exit 1
fi

ln -sfn "$world" "$px4/Tools/simulation/gz/worlds/farm_1ha_project.sdf"
ln -sfn "$models_dir/x500_farm_agri" "$px4/Tools/simulation/gz/models/x500_farm_agri"

PX4_BIN="$px4/build/px4_sitl_default/bin/px4"
[[ -x "$PX4_BIN" ]] || { echo "Khong tim thay $PX4_BIN" >&2; exit 1; }

if [[ -f "$px4/build/px4_sitl_default/rootfs/gz_env.sh" ]]; then
    set +u
    source "$px4/build/px4_sitl_default/rootfs/gz_env.sh"
    set -u
fi

unset PX4_GZ_MODEL_NAME PX4_GZ_STANDALONE HEADLESS
export GZ_SIM_RESOURCE_PATH="${models_dir}:${px4}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
export PX4_GZ_MODELS="${px4}/Tools/simulation/gz/models"
export PX4_GZ_WORLDS="${px4}/Tools/simulation/gz/worlds"
export GZ_IP=127.0.0.1
export PX4_SYS_AUTOSTART=4001
export PX4_GZ_WORLD=farm_1ha_project
export PX4_GZ_MODEL_POSE="$pose"
export PX4_SIM_MODEL="$sim_model"

cd "$px4"

# Giu stdin o trang thai cho (khong EOF) de chan pxh> xa log hang GB
FIFO="$(mktemp -u /tmp/px4_stdin.XXXXXX)"
mkfifo "$FIFO"
exec 3<>"$FIFO"
rm -f "$FIFO"

"$PX4_BIN" <&3 &
PX4_PID=$!

cleanup_world() {
    exec 3>&- 2>/dev/null || true
    kill -TERM "$PX4_PID" 2>/dev/null || true
    wait "$PX4_PID" 2>/dev/null || true
}
trap cleanup_world EXIT INT TERM

wait "$PX4_PID"
