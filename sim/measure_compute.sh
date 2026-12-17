#!/usr/bin/env bash
# Measure the compute of every stage of a finished sim run, without touching its outputs.
#
#   sim/measure_compute.sh RUN [VARIANT] [RENDER_FRAMES]
#
# Each stage runs under sim/monitor.py (CPU, RAM, NVIDIA GPU, Intel iGPU) in RUN/compute/tmp_*,
# reading the run's world, walk, camera frames and bag. The camera render is timed on
# RENDER_FRAMES frames (default 150 of each camera) and scaled up in the report; everything else
# runs in full. Results: RUN/compute/results.jsonl (+ one CSV of samples per stage).
here="$(cd "$(dirname "$0")" && pwd)"; root="$(cd "$here/.." && pwd)"
source "$root/scripts/jetson/env.sh" >/dev/null 2>&1 || true  # before set -u: it reads unset variables
set -euo pipefail
run="$(realpath "$1")"; variant="${2:-house}"; frames="${3:-150}"
venv="${DT_VENV:-$HOME/dt_data/venvs/dt}"; ws="$root/ros2_ws"
DT_SIM="$venv/bin/dt_sim"; DTP="$venv/bin/dtp"; BL="$here/blender/bl.sh"
out="$run/compute"; mkdir -p "$out"; res="$out/results.jsonl"; : >"$res"
M() { local name="$1"; shift; echo "== $name"; /usr/bin/python3 "$here/monitor.py" --name "$name" --out "$res" --samples "$out/$name.csv" -- "$@" \
        >"$out/$name.log" 2>&1 || { echo "FAILED $name (see $out/$name.log)"; tail -3 "$out/$name.log"; }; tail -1 "$res"; }
ros() { env -u VIRTUAL_ENV PATH="/usr/bin:/bin:/usr/local/bin" bash -c \
  "source /opt/ros/humble/setup.bash && source '$ws/install/setup.bash' && $*"; }
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-45}"

M idle sleep 20  # baseline: the desktop and displays, nothing of ours running

# render: a sample of the walk, in a scratch run that links the world, rig and walk
r="$out/tmp_render"; rm -rf "$r"; mkdir -p "$r"
for f in world device trajectory.csv rig_sim.json rig_sim.yaml; do [ -e "$run/$f" ] && cp -as "$run/$f" "$r/$f"; done
M render_sample "$BL" render_cams.py --out "$r" --variant "$variant" --rate 10 --samples 16 --max-frames "$frames"
v="$out/tmp_views"; rm -rf "$v"; mkdir -p "$v"
for f in world device trajectory.csv rig_sim.json rig_sim.yaml; do [ -e "$run/$f" ] && cp -as "$run/$f" "$v/$f"; done
M views "$BL" render_views.py --out "$v" --variant "$variant"
rm -rf "$r" "$v"

M sensors "$DT_SIM" bag "$run" --profile mid360 --variant "$variant" --out "$out/tmp_bag" --overwrite
rm -rf "$out/tmp_bag"

# replay: the real ROS stack (FAST-LIO) on the recorded sensors, recorded as a session
sess="$out/tmp_session"
cat >"$out/replay.sh" <<EOF
set -u
$(declare -f ros)
ws='$ws'; pids=()
rm -rf '$sess'; mkdir -p '$sess'; cp '$run/rig_sim.yaml' '$sess/rig.yaml'
setsid bash -c "\$(declare -f ros); ws='$ws'; ros ros2 launch dt_bringup capture.launch.py profile:=mid360 driver:=false camera:=false use_sim_time:=true monitor:=false" >'$sess/stack.log' 2>&1 & pids+=(\$!)
sleep 4
setsid bash -c "\$(declare -f ros); ws='$ws'; ros ros2 bag record -s mcap -o '$sess/bag' /dt/lidar/points /dt/lidar/imu /Odometry $(python3 -c "
import json; rig = json.load(open('$run/rig_sim.json'))
print(' '.join(t for c in rig.get('cameras', []) for t in (c['image_topic'], c['info_topic'])))") /sim/ground_truth/odometry" >'$sess/record.log' 2>&1 & pids+=(\$!)
sleep 2
ros ros2 bag play '$run/bag_$variant' --clock -r 1.0 >'$sess/play.log' 2>&1
sleep 3
for p in "\${pids[@]}"; do kill -INT -- "-\$p" 2>/dev/null || true; done
sleep 5
for p in "\${pids[@]}"; do kill -KILL -- "-\$p" 2>/dev/null || true; done
EOF
M replay bash "$out/replay.sh"

# processing, step by step, on that fresh session
M ingest "$DTP" ingest "$sess"
M refine "$DTP" refine "$sess"
M fuse "$DTP" fuse "$sess" --self-zone 0.8
M texture "$DTP" texture "$sess"
M colour "$DTP" colorize "$sess"
M quality "$venv/bin/python" "$root/scripts/analysis/map_quality.py" "$sess"
M eval "$DT_SIM" eval "$run" --session "$sess" --variant "$variant"
M colour_eval "$DT_SIM" colour-eval "$run" --session "$sess" --variant "$variant" --name colour_eval_measure
# eval rewrote eval_<variant>.json from this session; put the original run's back
"$DT_SIM" eval "$run" --session "$run/session" --variant "$variant" >/dev/null 2>&1 || true
echo "done -> $res"
