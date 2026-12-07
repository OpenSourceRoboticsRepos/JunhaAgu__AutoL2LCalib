#!/bin/bash
# Headless AutoL2LCalib demo (GNU Octave). Expects the authors' datasets mounted at /data
# (the folder that contains config_1 ... four_lidars) and writes results to /out.
#   DEMO_SETS  : space-separated two-LiDAR sets "config/board" (default: "config_1/cut config_1/chess config_1/long")
#   DEMO_PAIRS : four_lidars pairs "AB" (default: "01 12"; "" to skip). "01 12 23 30" adds the
#                4-LiDAR loop closure, but pair 3-0 (relative rotation near 180 deg) crashes in
#                upstream se3Log/logm (initialOptimization) and 2-3 converges only in some runs.
#   DEMO_JOBS  : calibrations run in parallel (default 3; each Octave process uses 1 core)
set -u
DATA=${DATA:-/data}; OUT=${OUT:-/out}
DEMO_SETS=${DEMO_SETS-config_1/cut config_1/chess config_1/long}
DEMO_PAIRS=${DEMO_PAIRS-01 12}
DEMO_JOBS=${DEMO_JOBS:-3}
if [ ! -f "$DATA/READ_ME.txt" ] && [ ! -d "$DATA/config_1" ]; then
  echo "[demo] no dataset at $DATA (mount the unzipped datasets/ folder with -v <data>:/data:ro)"
  echo "[demo] RESULT: FAIL"; exit 1
fi
mkdir -p "$OUT"
jobs_list=()
for s in $DEMO_SETS; do
  cfg=${s%/*}; board=${s#*/}
  jobs_list+=("$DATA/$cfg/ $board 1cams2lidars $OUT/${cfg}_${board}")
done
# four_lidars: build two-LiDAR views (symlinks + association.txt) for each pair
FL=/tmp/four_lidars
for p in $DEMO_PAIRS; do
  a=${p:0:1}; b=${p:1:1}; d=$FL/pair$p
  mkdir -p "$d"
  ln -sfn "$DATA/four_lidars/calibration/lidar$a" "$d/lidar0"
  ln -sfn "$DATA/four_lidars/calibration/lidar$b" "$d/lidar1"
  awk 'NR==1{print "#time_us lidar0 lidar1"; next} {print $1" /lidar0/"substr($'"$((a+4))"',9)" /lidar1/"substr($'"$((b+4))"',9)" "}' \
      "$DATA/four_lidars/calibration/association.txt" > "$d/association.txt"
  jobs_list+=("$FL/ pair$p 0cams2lidars $OUT/four_lidars_pair$p")
done
echo "[demo] $(nproc) visible cores, ${#jobs_list[@]} calibrations, $DEMO_JOBS in parallel"
t0=$(date +%s)
printf '%s\n' "${jobs_list[@]}" | xargs -P "$DEMO_JOBS" -L 1 bash -c \
  '/opt/docker/run_one.sh "$0" "$1" "$2" "$3" > /dev/null 2>&1; echo "[demo] finished $1 (exit $?)"'
echo "[demo] total wall time: $(( $(date +%s) - t0 )) s"
python3 /opt/docker/summarize.py "$OUT" $DEMO_PAIRS
