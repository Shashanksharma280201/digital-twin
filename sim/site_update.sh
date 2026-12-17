#!/usr/bin/env bash
# Post-processing server, after each walk: merge the processed walk into the site's master twin
# (the next version), build that version's web tiles, and (sim) score it against the real changes.
#
#   sim/site_update.sh SITE NEW_RUN [--init FIRST_RUN] [--changes day2|day3] [--consolidate]
#
#   --consolidate      afterwards, fuse every walk so far into one mesh (the deep pass: more detail,
#                      less noise) and publish it as one more version
#   --init FIRST_RUN   start the site from the first walk when SITE has no site.json yet
#   --changes STATE    sim only: score with sim/change_eval.py against house.py's STATE changes
#
# Each step's seconds go to SITE/vNNN/timing.txt. Serve the site with
#   python3 digital-twin-webapp/server/app.py --site SITE --run NEW_RUN
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
site="$1"; new="$2"; shift 2
first=""; changes=""; deep=0
while [ $# -gt 0 ]; do
  case "$1" in
    --init) first="$2"; shift ;;
    --changes) changes="$2"; shift ;;
    --consolidate) deep=1 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
venv="${DT_VENV:-$HOME/dt_data/venvs/dt}"
tiles="$root/digital-twin-webapp/tools/build_tiles.py"

if [ ! -f "$site/site.json" ]; then
  [ -n "$first" ] || { echo "no site at $site; give --init FIRST_RUN" >&2; exit 2; }
  "$venv/bin/dtp" site init "$site" "$first/session" >/dev/null
  echo "[site] started $site from $first"
fi
if [ ! -f "$site/v001/web/meta.json" ]; then
  /usr/bin/python3 "$tiles" "$site/v001/products" "$site/v001/web" > "$site/v001/tiles.log" 2>&1
fi

t0=$SECONDS
log="$site/add.log"
"$venv/bin/dtp" site add "$site" "$new/session" > "$log" 2>&1 || { tail -20 "$log"; exit 1; }
v="$(/usr/bin/python3 -c "import json; print(json.load(open('$site/site.json'))['versions'][-1]['dir'])")"
mv "$log" "$site/$v/add.log"
echo "update $((SECONDS - t0))" > "$site/$v/timing.txt"
echo "[site] $v: update $((SECONDS - t0)) s"

t0=$SECONDS
/usr/bin/python3 "$tiles" "$site/$v/products" "$site/$v/web" --level-from "$site/v001/web/meta.json" \
  > "$site/$v/tiles.log" 2>&1
echo "tiles $((SECONDS - t0))" >> "$site/$v/timing.txt"
echo "[site] $v: tiles $((SECONDS - t0)) s"

if [ -n "$changes" ]; then
  first_run="$(/usr/bin/python3 -c "
import json, pathlib; print(pathlib.Path(json.load(open('$site/site.json'))['versions'][0]['session']).parent)")"
  "$venv/bin/python" "$here/change_eval.py" --base "$first_run" --update "$site/$v/products" --changes "$changes" \
    | "$venv/bin/python" -c "
import json, sys
d = json.load(sys.stdin)
print('[site] $v: real changes', d['real_changes'], 'observable', d['observable'], 'found', d['found_of_observable'],
      'right kind', d['right_kind_of_observable'], 'false alarms', d['false_alarms'], f\"({d['false_alarm_m2']} m2)\")"
fi

if [ "$deep" -eq 1 ]; then
  t0=$SECONDS
  "$venv/bin/dtp" site consolidate "$site" > "$site/consolidate.log" 2>&1 || { tail -20 "$site/consolidate.log"; exit 1; }
  v="$(/usr/bin/python3 -c "import json; print(json.load(open('$site/site.json'))['versions'][-1]['dir'])")"
  mv "$site/consolidate.log" "$site/$v/consolidate.log"
  echo "consolidate $((SECONDS - t0))" > "$site/$v/timing.txt"
  echo "[site] $v: all walks fused and textured $((SECONDS - t0)) s"
  t0=$SECONDS
  /usr/bin/python3 "$tiles" "$site/$v/products" "$site/$v/web" --level-from "$site/v001/web/meta.json" \
    > "$site/$v/tiles.log" 2>&1
  echo "tiles $((SECONDS - t0))" >> "$site/$v/timing.txt"
  echo "[site] $v: tiles $((SECONDS - t0)) s"
fi
