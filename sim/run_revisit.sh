#!/usr/bin/env bash
# Revisit test: the robot walks the same patrol again a few days later, after the site has changed
# (house.py DAY2_CHANGES: material used up, things moved, a new stack). Records and processes the
# second walk exactly like the first, then `dtp update` merges it into the first walk's twin.
#
#   RECORD (sim)  world (DT_HOUSE_STATE=day2), device copied from the base run, walk (a new random
#                 route each walk), record (cameras + LiDAR + IMU at once, like the device), replay
#                 (bridge + FAST-LIO)
#   PROCESS       scripts/process_session.sh on the new session
#   UPDATE        dtp update BASE_SESSION NEW_SESSION -> BASE/updates/<name>
#
# Usage: sim/run_revisit.sh [--state day2|day3] [--base RUN] [--run DIR] [--cam-rate 5] [--seed N] [--route tour]
#   Each walk takes a new random route unless --seed (repeat a route) or --route tour (fixed tour).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"

base="${DT_DATA:-$HOME/dt_data}/sim/house"; run=""; cam_rate=5; seed=""; rate=1.0; state=day2
while [ $# -gt 0 ]; do
  case "$1" in
    --base) base="$2"; shift ;;
    --run) run="$2"; shift ;;
    --cam-rate) cam_rate="$2"; shift ;;
    --seed) seed="$2"; shift ;;
    --route) route="$2"; shift ;;
    --state) state="$2"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
run="${run:-${base}_${state}}"
variant=house
ws="${DT_WS:-$root/ros2_ws}"
venv="${DT_VENV:-${DT_DATA:-$HOME/dt_data}/venvs/dt}"
DT_SIM="$venv/bin/dt_sim"; DTP="$venv/bin/dtp"
BL="$here/blender/bl.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-44}"
export DT_HOUSE_STATE="$state"
mkdir -p "$run/logs"
timing="$run/timing.txt"; touch "$timing"

stage() {
  local name="$1" t0=$SECONDS; shift
  printf '\033[1;36m[revisit] %-10s\033[0m ' "$name"
  if "$@" >"$run/logs/$name.log" 2>&1; then
    echo "$((SECONDS - t0)) s"; echo "$name $((SECONDS - t0))" >>"$timing"
  else
    echo "FAILED (see $run/logs/$name.log)"; tail -5 "$run/logs/$name.log"; exit 1
  fi
}
ros() {
  env -u VIRTUAL_ENV PATH="/usr/bin:/bin:/usr/local/bin" bash -c \
    "source /opt/ros/humble/setup.bash && source '$ws/install/setup.bash' && $*"
}
camera_topics() {
  "$venv/bin/python" -c "
import json
rig = json.load(open('$run/rig_sim.json'))
print(' '.join(t for c in rig.get('cameras', []) for t in (c['image_topic'], c['info_topic'])))"
}
replay() {
  local sess="$run/session" pids=()
  rm -rf "$sess"; mkdir -p "$sess"; cp "$run/rig_sim.yaml" "$sess/rig.yaml"
  setsid bash -c "$(declare -f ros); ws='$ws'; ros ros2 launch dt_bringup capture.launch.py profile:=mid360 \
      driver:=false camera:=false use_sim_time:=true monitor:=false" >"$sess/stack.log" 2>&1 & pids+=($!)
  sleep 4
  setsid bash -c "$(declare -f ros); ws='$ws'; ros ros2 bag record -s mcap -o '$sess/bag' \
      /dt/lidar/points /dt/lidar/imu /Odometry $(camera_topics) /sim/ground_truth/odometry" \
      >"$sess/record.log" 2>&1 & pids+=($!)
  sleep 2
  ros ros2 bag play "$run/bag_$variant" --clock -r "$rate" >"$sess/play.log" 2>&1
  sleep 3
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 5
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
}
copy_device() {
  cp "$base/rig_sim.yaml" "$base/rig_sim.json" "$run/"
  mkdir -p "$run/device"; cp "$base"/device/* "$run/device/"
}

echo "[revisit] base $base -> run $run"
[ -f "$run/world/mesh_$variant.npz" ] || stage world "$BL" gen_world.py --out "$run" --variant "$variant"
[ -f "$run/rig_sim.yaml" ] || stage device copy_device
[ -f "$run/trajectory.csv" ] || stage walk "$BL" walk.py --out "$run" --variant "$variant" --route "${route:-random}" ${seed:+--seed "$seed"}
record() {  # the handheld device: cameras, LiDAR and IMU recorded at once into one time-ordered bag
  "$BL" render_cams.py --out "$run" --variant "$variant" --rate "$cam_rate" --samples 16 \
    >"$run/logs/record_cameras.log" 2>&1 &
  local cams=$!
  "$DT_SIM" bag "$run" --profile mid360 --variant "$variant" --out "$run/bag_$variant" --overwrite \
    --follow-cameras "$cam_rate" >"$run/logs/record_sensors.log" 2>&1 &
  local sensors=$!
  local ok=0
  wait "$cams" || ok=1
  wait "$sensors" || ok=1
  return $ok
}
[ -d "$run/bag_$variant" ] || stage record record
[ -f "$run/session/bag/metadata.yaml" ] || stage replay replay
[ -f "$run/session/products/textured/mesh.obj" ] || stage process bash "$root/scripts/process_session.sh" "$run/session"
stage eval "$DT_SIM" eval "$run" --session "$run/session" --variant "$variant"
echo "[revisit] done; next: dtp update $base/session $run/session"
