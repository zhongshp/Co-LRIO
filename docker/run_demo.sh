#!/usr/bin/env bash
# Headless Co-LRIO demo: 3 robots + central server on an S3E sequence, then ATE with evo.
#
#   run_demo.sh [SEQ] [RATE] [MAX_ATE]
#     SEQ      S3E sequence dir name under $DATA_DIR (default S3E_Playground_3, S3Ev2, 1.8 GB)
#     RATE     playback rate (default 0.5; the paper ran in real time on an i7-10700K)
#     MAX_ATE  PASS threshold on the mean ATE over the three robots, metres (default 2.0)
# Env: DATA_DIR (default /data), DURATION (bag seconds to play, 0 = all), OUT_DIR (default /data/results/<SEQ>)

SEQ=${1:-S3E_Playground_3}
RATE=${2:-0.5}
MAX_ATE=${3:-2.0}
DATA_DIR=${DATA_DIR:-/data}
DURATION=${DURATION:-0}
OUT_DIR=${OUT_DIR:-$DATA_DIR/results/$SEQ}
source /opt/ros/foxy/setup.bash
source /colcon_ws/install/setup.bash
set -u

if [ ! -f "$DATA_DIR/$SEQ/$SEQ.db3" ]; then
  /colcon_ws/src/Co-LRIO/docker/fetch_s3e.sh "$SEQ" "$DATA_DIR" || { echo "[demo] RESULT: FAIL (no data)"; exit 1; }
fi
mkdir -p "$OUT_DIR" "$HOME/co_lrio_output"
rm -f "$HOME"/co_lrio_output/*

echo "[demo] launching 3x co_lrio_lidar_odometry + co_lrio_concentrated_mapping (headless)"
ros2 launch /colcon_ws/src/Co-LRIO/docker/headless.launch.py > "$OUT_DIR/colrio.log" 2>&1 &
LAUNCH_PID=$!
sleep 8
echo "[demo] playing $SEQ at rate $RATE (Alpha->robot_0, Bob->robot_1, Carol->robot_2, /clock from bag)"
T0=$(date +%s)
python3 /colcon_ws/src/Co-LRIO/docker/s3e_player.py "$DATA_DIR/$SEQ" --rate "$RATE" --duration "$DURATION" 2>&1 | tee "$OUT_DIR/player.log"
echo "[demo] playback took $(( $(date +%s) - T0 )) s; waiting for the back end"
sleep 20
echo "[demo] calling /save_files"
timeout 120 ros2 service call /save_files co_lrio/srv/SaveFiles "{destination: ''}" | tail -2
sleep 3
kill -INT $LAUNCH_PID
for _ in $(seq 20); do kill -0 $LAUNCH_PID 2>/dev/null || break; sleep 0.5; done
{ kill -9 $LAUNCH_PID; pkill -9 -f co_lrio_; } >/dev/null 2>&1; wait $LAUNCH_PID 2>/dev/null
cp "$HOME"/co_lrio_output/* "$OUT_DIR"/ 2>/dev/null
grep -c "ERROR\|error" "$OUT_DIR/colrio.log" | sed 's/^/[demo] error lines in node log: /'

names=(alpha bob carol)
sum=0; n=0
for i in 0 1 2; do
  est="$OUT_DIR/robot_${i}_tum_trajectory.txt"
  gt="$DATA_DIR/$SEQ/${names[$i]}_gt.txt"
  if [ ! -s "$est" ]; then echo "[demo] robot_$i (${names[$i]}): no trajectory"; continue; fi
  # translation ATE, SE(3) Umeyama alignment of the estimate (world frame) to the GNSS ground truth
  ate=$(evo_ape tum "$gt" "$est" -a --t_max_diff 0.5 --save_results "$OUT_DIR/ape_robot_$i.zip" --no_warnings 2>&1 \
        | awk '/rmse/{print $2}')
  gtn=$(wc -l < "$gt")
  kf=$(wc -l < "$est")
  echo "[demo] robot_$i (${names[$i]}): $kf keyframes (GT poses: $gtn), ATE RMSE = ${ate:-n/a} m"
  if [ -n "$ate" ]; then sum=$(python3 -c "print($sum+$ate)"); n=$((n+1)); fi
done
if [ "$n" -eq 3 ]; then
  mean=$(python3 -c "print(round($sum/3,3))")
  echo "[demo] mean ATE over 3 robots = $mean m (threshold $MAX_ATE m)"
  if python3 -c "import sys; sys.exit(0 if $mean < $MAX_ATE else 1)"; then
    echo "[demo] RESULT: PASS"; exit 0
  fi
fi
echo "[demo] RESULT: FAIL"; exit 1
