#!/usr/bin/env bash
# Play the converted ROS1 bag on Ubuntu 20.04 / ROS Noetic and verify it end to end.
# Usage: bash run_bag_playback_probe.sh [rate] [full|short]
#   rate: playback speed factor (default 1.0 = real time, 193.7 s)
#   second argument: "full" (default) or "short" (10 s slice smoke test)
RATE="${1:-1.0}"
MODE="${2:-full}"
BAG="${BAG:-/mnt/e/download/indoor_slam_mapping/converted_ros1_noetic/indoor_slam_mapping_ros1.bag}"
TOOLS_DIR="${TOOLS_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
MSG_WS="${MSG_WS:-$HOME/slam_work/ros1_msg_ws}"
LOG_DIR="${LOG_DIR:-$HOME/slam_work/playback_logs}"
STAMP="$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"
PLAY_LOG="$LOG_DIR/play_${STAMP}.log"
PROBE_LOG="$LOG_DIR/probe_${STAMP}.log"
PROBE_OUT="$LOG_DIR/probe_${STAMP}.json"
CORE_LOG="$LOG_DIR/roscore_${STAMP}.log"
PLAYER_STARTED=0

source /opt/ros/noetic/setup.bash
# Message-only overlay for livox_ros_driver2/CustomMsg (md5 must match the bag).
source "$MSG_WS/devel/setup.bash"
set -u
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
export ROS_IP="${ROS_IP:-127.0.0.1}"
export ROS_LOG_DIR="$LOG_DIR/roslog_$STAMP"
mkdir -p "$ROS_LOG_DIR"

cleanup() {
  if [ "${PROBE_PID:-}" != "" ] && kill -0 "$PROBE_PID" 2>/dev/null; then
    kill -INT "$PROBE_PID" 2>/dev/null
    sleep 0.5
  fi
  if [ "$PLAYER_STARTED" = "1" ] && [ "${CORE_PID:-}" != "" ]; then
    kill -INT "$CORE_PID" 2>/dev/null
    wait "$CORE_PID" 2>/dev/null
  fi
}
trap cleanup EXIT

if timeout 2 rostopic list >/dev/null 2>&1; then
  echo "Using an already-running ROS master at $ROS_MASTER_URI"
else
  roscore > "$CORE_LOG" 2>&1 &
  CORE_PID=$!
  PLAYER_STARTED=1
  for i in $(seq 1 60); do
    timeout 1 rostopic list >/dev/null 2>&1 && break
    sleep 0.3
  done
  echo "Started roscore (pid $CORE_PID)"
fi

echo "Bag: $BAG"
echo "Rate: $RATE   Mode: $MODE"
ls -lh "$BAG"
python3 -u "$TOOLS_DIR/ros1_playback_probe.py" --out "$PROBE_OUT" > "$PROBE_LOG" 2>&1 &
PROBE_PID=$!
for i in $(seq 1 100); do
  if rosnode list 2>/dev/null | grep -q bag_playback_probe; then break; fi
  sleep 0.2
done
if ! kill -0 "$PROBE_PID" 2>/dev/null; then
  echo "Probe failed to start:"; cat "$PROBE_LOG"; exit 1
fi
echo "Probe node registered; subscribers:"
rosnode info /bag_playback_probe 2>/dev/null | sed -n '/Subscriptions:/,/Services:/p' | head -15

T0=$(date +%s.%N)
if [ "$MODE" = "short" ]; then
  rosbag play --clock --quiet --rate "$RATE" -u 10 "$BAG" > "$PLAY_LOG" 2>&1
else
  rosbag play --clock --quiet --rate "$RATE" "$BAG" > "$PLAY_LOG" 2>&1
fi
PLAY_RC=$?
T1=$(date +%s.%N)
echo "rosbag play exit=$PLAY_RC  wall_seconds=$(python3 -c "print(round($T1-$T0,2))")"
sleep 3

# Give the probe a clean SIGINT so its final snapshot is written.
kill -INT "$PROBE_PID" 2>/dev/null
for i in $(seq 1 50); do kill -0 "$PROBE_PID" 2>/dev/null || break; sleep 0.2; done
if kill -0 "$PROBE_PID" 2>/dev/null; then kill -TERM "$PROBE_PID" 2>/dev/null; fi
wait "$PROBE_PID" 2>/dev/null
PROBE_RC=$?
echo "probe exit=$PROBE_RC"
echo "=== probe stdout tail ==="
tail -5 "$PROBE_LOG"
echo "=== probe snapshot ==="
cat "$PROBE_OUT"
echo
echo "=== count check ==="
python3 - "$PROBE_OUT" "$MODE" <<'EOF'
import json, sys
p, mode = sys.argv[1], sys.argv[2]
d = json.load(open(p))
counts, exp = d["counts"], d["expected"]
print("counts:", json.dumps(counts, sort_keys=True))
if mode == "short":
    print("short smoke test: counts are a prefix, exact full-count check skipped")
    sys.exit(0)
bad = []
for k, v in sorted(exp.items()):
    got = counts.get(k, 0)
    ok = got == v
    print(("PASS" if ok else "FAIL"), k, "expected", v, "got", got)
    if not ok: bad.append(k)
print("ALL COUNTS MATCH" if not bad else "MISMATCH: " + str(bad))
sys.exit(0 if not bad else 1)
EOF
VERDICT=$?
echo "VERDICT=$VERDICT"
cp -f "$PROBE_OUT" "$LOG_DIR/last_probe.json"
exit "$VERDICT"
