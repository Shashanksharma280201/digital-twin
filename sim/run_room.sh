#!/usr/bin/env bash
# Camera-layout test in the Blender sim: a furnished room scanned with the Mid-360 (upright, as on the
# real rig) and three cameras (front, left45, right45) on one walk, then coloured with each layout.
#
#   RECORD (sim)  world (room), device (Mid-360 upright + 3 cameras), walk (2 laps around the table),
#                 render (all cameras + 40 ground-truth evaluation views), sensors (driver-native bag),
#                 replay (real stack: bridge + FAST-LIO on sim time, recorded like dt_session)
#   PROCESS       scripts/process_session.sh once (LiDAR steps + colour with all cameras), then texture
#                 + colour again per layout on the same map and mesh, so only the cameras differ
#   SCORE         dt_sim eval (trajectory, map) and dt_sim colour-eval per layout
#
# Usage: sim/run_room.sh [--variant room|house] [--run DIR] [--walk loops|full] [--cam-rate 10] [--rate 1.0]
#                        [--layouts "front left45,right45 ..."]
#   --variant house: the two-storey house under construction (sim/blender/house.py); its walk
#   (house.HOUSE_TOUR) covers both floors via the stairs, so --walk does not apply.
#   --walk full: 3 laps (tilted down, nodding with a 360 deg turn at each corner, level with glances)
#   so every surface is seen floor to ceiling; default "loops" is 2 level laps.
#   Each layout is a comma-separated list of rig camera names; default "front" vs "left45,right45"
#   (and all three). Stages whose outputs exist are skipped; delete the files to redo them.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"

run=""; cam_rate=10; rate=1.0; walk=loops; variant=room; layouts="front left45,right45 front,left45,right45"
while [ $# -gt 0 ]; do
  case "$1" in
    --run) run="$2"; shift ;;
    --cam-rate) cam_rate="$2"; shift ;;
    --rate) rate="$2"; shift ;;
    --layouts) layouts="$2"; shift ;;
    --walk) walk="$2"; shift ;;
    --variant) variant="$2"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
run="${run:-${DT_DATA:-$HOME/dt_data}/sim/$variant}"
ws="${DT_WS:-$root/ros2_ws}"
venv="${DT_VENV:-${DT_DATA:-$HOME/dt_data}/venvs/dt}"
DT_SIM="$venv/bin/dt_sim"; DTP="$venv/bin/dtp"
BL="$here/blender/bl.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-44}"
mkdir -p "$run/logs"
timing="$run/timing.txt"; : >"$timing"

stage() {  # stage NAME CMD... ; logs to $run/logs/NAME.log, records the seconds taken
  local name="$1" t0=$SECONDS; shift
  printf '\033[1;36m[%s] %-14s\033[0m ' "$variant" "$name"
  if "$@" >"$run/logs/$name.log" 2>&1; then
    echo "$((SECONDS - t0)) s"; echo "$name $((SECONDS - t0))" >>"$timing"
  else
    echo "FAILED (see $run/logs/$name.log)"; tail -5 "$run/logs/$name.log"; exit 1
  fi
}
ros() {  # a clean ROS environment (no venv on PATH)
  env -u VIRTUAL_ENV PATH="/usr/bin:/bin:/usr/local/bin" bash -c \
    "source /opt/ros/humble/setup.bash && source '$ws/install/setup.bash' && $*"
}
camera_topics() {  # image + info topic of every rig camera
  "$venv/bin/python" -c "
import json, sys
rig = json.load(open('$run/rig_sim.json'))
print(' '.join(t for c in rig.get('cameras', []) for t in (c['image_topic'], c['info_topic'])))"
}

replay() {  # driver-native bag -> real stack on sim time -> session/bag (what dt_session records)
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

layout() {  # layout CAMS: a session sharing the bag, map and mesh, coloured with these cameras only
  local cams="$1" name="layout_${1//,/+}" sess
  sess="$run/$name"
  rm -rf "$sess"; mkdir -p "$sess/products"
  ln -s "$run/session/bag" "$sess/bag"; cp "$run/session/rig.yaml" "$sess/"
  for f in traj_lidar.tum traj_lidar_odom.tum map.laz map_loose.laz mesh.ply; do
    [ -e "$run/session/products/$f" ] && cp "$run/session/products/$f" "$sess/products/"
  done
  "$DTP" texture "$sess" --cameras "$cams"
  "$DTP" colorize "$sess" --cameras "$cams"
  "$DT_SIM" colour-eval "$run" --session "$sess" --variant "$variant"
}

echo "[$variant] run dir $run"
[ -f "$run/world/mesh_$variant.npz" ] || stage world "$BL" gen_world.py --out "$run" --variant "$variant"
[ -f "$run/rig_sim.yaml" ] || stage device "$BL" gen_device.py --out "$run" --profile mid360 --mount upright \
  --side-cameras --render
[ -f "$run/trajectory.csv" ] || stage walk "$BL" walk.py --out "$run" --variant "$variant" --pattern "$walk"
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
[ -f "$run/eval_views/poses.csv" ] || stage views "$BL" render_views.py --out "$run" --variant "$variant"
[ -f "$run/session/bag/metadata.yaml" ] || stage replay replay
[ -f "$run/session/products/textured/mesh.obj" ] || stage process bash "$root/scripts/process_session.sh" "$run/session"
stage eval "$DT_SIM" eval "$run" --session "$run/session" --variant "$variant"
for cams in $layouts; do
  stage "layout_${cams//,/+}" layout "$cams"
done

echo
"$venv/bin/python" - "$run" "$variant" $layouts <<'EOF'
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
variant = sys.argv[2]
ev = json.loads((run / f"eval_{variant}.json").read_text())
t, m = ev["trajectory"]["aligned"], ev.get("map_surface", {})
print(f"[{variant}] trajectory {t['rmse_m'] * 100:.1f} cm rmse; map shape {m.get('mean_m', float('nan')) * 1000:.1f} mm mean, "
      f"completeness {m.get('completeness_pct', float('nan')):.0f} %")
print(f"{'layout':28s} {'coverage %':>10s} {'PSNR dB':>8s} {'PSNR all':>9s} {'detail':>7s} {'true':>6s} {'points %':>9s}")
for cams in sys.argv[3:]:
    r = json.loads((run / f"layout_{cams.replace(',', '+')}" / "products" / "colour_eval.json").read_text())
    print(f"{cams:28s} {r['coverage_pct']:10.1f} {r['psnr_db']:8.2f} {r['psnr_all_db']:9.2f} {r['detail']:7.0f} "
          f"{r['detail_true']:6.0f} {r['points_coloured_pct']:9.1f}")
EOF
