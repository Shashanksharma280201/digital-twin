#!/usr/bin/env bash
# After sim/run_revisit.sh: merge the second walk into the twin, build its web tiles, score it.
#   sim/update_twin.sh [BASE_RUN] [NEW_RUN] [NAME]
# Then serve the live revisit:
#   python3 digital-twin-webapp/server/app.py --run NEW_RUN --tiles BASE_RUN/web/v1 --update BASE_RUN/updates/NAME
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
base="${1:-$HOME/dt_data/sim/house}"; new="${2:-${base}_day2}"; name="${3:-day2}"
venv="${DT_VENV:-$HOME/dt_data/venvs/dt}"
out="$base/updates/$name"
mkdir -p "$out"
t0=$SECONDS
"$venv/bin/dtp" update "$base/session" "$new/session" --out "$out" > "$out/update.log" 2>&1
echo "update      $((SECONDS - t0)) s"; t0=$SECONDS
[ -f "$base/web/v1/meta.json" ] || /usr/bin/python3 "$root/digital-twin-webapp/tools/build_tiles.py" \
  "$base/session/products" "$base/web/v1" > "$base/web/v1.log" 2>&1
/usr/bin/python3 "$root/digital-twin-webapp/tools/build_tiles.py" "$out" "$out/web" \
  --level-from "$base/web/v1/meta.json" > "$out/tiles.log" 2>&1
echo "tiles       $((SECONDS - t0)) s"
"$venv/bin/python" "$here/change_eval.py" --base "$base" --update "$out"
