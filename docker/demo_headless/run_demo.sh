#!/bin/bash
# Preprocess the five Livox bags, refine from the published automatic guess, and compare with docs/example.md.
# Expects the bags in /data/livox (see get_data.sh). Writes to /out. Exit code 0 only if the criterion is met.
set -eo pipefail
here=$(dirname "$(readlink -f "$0")")
data=${DATA:-/data/livox}
out=${OUT:-/out}
max_t=0.010  # m, smallest translation error of Table IV (several pairs together) of the paper
max_r=0.132  # deg
[ -d "$data" ] || { echo "[demo] no bags in $data"; exit 2; }
[ -w "$out" ] || { echo "[demo] $out is not writable by uid $(id -u)"; exit 2; }

pre=$out/livox_preprocessed
if [ ! -f "$pre/done" ]; then
  echo "[demo] preprocessing"
  ros2 run direct_visual_lidar_calibration preprocess -a "$data" "$pre" > "$out/preprocess.log" 2>&1 \
    || { tail -5 "$out/preprocess.log"; exit 1; }
  touch "$pre/done"
fi

python3 "$here/evaluate.py" setinit "$pre" refinit
read -r t0 r0 < <(python3 "$here/evaluate.py" compare "$pre/calib.json:init_T_lidar_camera" ref)
echo "[demo] start (published automatic guess): $t0 m, $r0 deg from the published result"
SECONDS=0
timeout "${LIMIT:-3600}" ros2 run direct_visual_lidar_calibration calibrate "$pre" --background --auto_quit \
  > "$out/calibrate.log" 2>&1 || { tail -5 "$out/calibrate.log"; echo "[demo] RESULT: FAIL (calibrate stopped)"; exit 1; }
read -r t r < <(python3 "$here/evaluate.py" compare "$pre/calib.json" ref)
cp "$pre/calib.json" "$out/result.json"
echo "[demo] after calibrate (${SECONDS} s):              $t m, $r deg from the published result"
ok=1
check() {
  if awk -v a="$2" -v b="$3" 'BEGIN {exit !(a <= b)}'; then s=PASS; else s=FAIL; ok=0; fi
  echo "[demo] $1: $2 $4 (limit $3 $4) $s"
}
check translation "$t" "$max_t" m
check rotation "$r" "$max_r" deg
if [ "$ok" = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
