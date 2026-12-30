#!/bin/bash
# How far may the initial guess be away? Refine the five Livox bags from perturbed starts (run run_demo.sh first).
# Each start is the demo result moved by up to 0.5 m and turned by up to 1.0 deg (random direction and axis, fixed seeds).
# Usage: run_starts.sh TYPE [SEED...]      TYPE: nid_bfgs or nid_nelder_mead; default seeds 0 to 9
# This prints a table and a count, there is no pass or fail. Environment: EXTRA (more options of calibrate),
# TAG (name of the output folder), REPEAT=n (run calibrate n times, each time from the previous result).
set -eo pipefail
here=$(dirname "$(readlink -f "$0")")
out=${OUT:-/out}
type=${1:?usage: run_starts.sh nid_bfgs|nid_nelder_mead [SEED...]}
shift
[ $# -gt 0 ] || set -- 0 1 2 3 4 5 6 7 8 9
pre=$out/livox_preprocessed
ref=$out/result.json
[ -f "$ref" ] || { echo "run run_demo.sh first"; exit 2; }
max_t=0.059  # m, average errors of Table II (Livox and pinhole camera) of the paper
max_r=0.579  # deg
near=0
for seed in "$@"; do
  d=$out/starts/${TAG:-$type}/$seed
  mkdir -p "$d"
  ln -sf "$pre"/*.png "$pre"/*.ply "$d"/
  cp "$ref" "$d/calib.json"
  python3 "$here/evaluate.py" setinit "$d" "$ref" --seed "$seed"
  read -r t0 r0 < <(python3 "$here/evaluate.py" compare "$d/calib.json:init_T_lidar_camera" "$ref")
  line="seed $seed: start $t0 m $r0 deg"
  SECONDS=0
  for ((k = 1; k <= ${REPEAT:-1}; k++)); do
    [ "$k" = 1 ] || python3 "$here/evaluate.py" setinit "$d" "$d/calib.json"
    # shellcheck disable=SC2086
    timeout "${LIMIT:-3600}" ros2 run direct_visual_lidar_calibration calibrate "$d" --background --auto_quit \
      --registration_type "$type" $EXTRA > "$d/calibrate_$k.log" 2>&1 || { line="$line | calibrate stopped"; t=9; r=9; break; }
    read -r t r < <(python3 "$here/evaluate.py" compare "$d/calib.json" "$ref")
    cp "$d/calib.json" "$d/calib_$k.json"
    line="$line | $t m $r deg"
  done
  if awk -v t="$t" -v r="$r" -v mt="$max_t" -v mr="$max_r" 'BEGIN {exit !(t <= mt && r <= mr)}'; then
    near=$((near + 1)); line="$line | back"
  else
    line="$line | not back"
  fi
  echo "[$type] $line (${SECONDS} s)"
done
echo "[$type] $near of $# starts came back to within $max_t m and $max_r deg of the demo result"
