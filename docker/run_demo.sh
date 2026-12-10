#!/bin/bash
# Headless Realm demo: 4 robots cross the cluttered `clutter` world under LoS constraints.
# For each variant in $VARIANTS (x $REPEATS runs, default 1) (default: "realm"; others: softmin eq6 noconn, see realm_variant.py):
#   gzserver + 4x(CMU dev-env + FAR planner) + 4x(scan_filter + pub_flipped_convexhull)
#   + upstream controller (multi_navigation.py) + ground-truth LoS monitor.
# Ends with "[demo] RESULT: PASS|FAIL" (PASS = Realm variant reaches all targets with the team
# LoS-connected; per-variant lines are informative).
set -u
source /los_ws/devel/setup.bash

DOMAIN=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT:-$((11300 + DOMAIN))}
export GAZEBO_MASTER_URI=http://localhost:${GAZEBO_PORT:-$((11345 + DOMAIN))}
export ROS_HOSTNAME=localhost
WORLD=${WORLD:-clutter}
TASK=${TASK:-env_clutter_demo}
SUFFIX=${TASK#env_${WORLD}}
VARIANTS=${VARIANTS:-realm}
ENABLE_MST=${ENABLE_MST:-true}
TIMEOUT=${DEMO_TIMEOUT:-420}
RES=${RESULTS:-/results}
PKG=/los_ws/src/connectivity_exploration
WORLD_FILE=$(rospack find p2os_urdf)/world/${WORLD}.world
TASK_FILE=$PKG/param/tasks/${TASK}.yaml
mkdir -p "$RES"
echo "[demo] master=$ROS_MASTER_URI gazebo=$GAZEBO_MASTER_URI world=$WORLD task=$TASK variants='$VARIANTS' mst=$ENABLE_MST"

cleanup() { pkill -INT -f realm_variant.py 2>/dev/null; pkill -INT -f roslaunch 2>/dev/null; sleep 5
            pkill -9 -f gzserver 2>/dev/null; pkill -9 -f rostopic 2>/dev/null; pkill -9 -f roslaunch 2>/dev/null
            pkill -9 -f rosmaster 2>/dev/null
            # make sure nothing of the previous run survives (a stale gzserver makes the next spawn segfault)
            for i in $(seq 1 30); do pgrep -f "gzserver|rosmaster|far_planner|realm_variant" >/dev/null || break
              pkill -9 -f "gzserver|rosmaster|far_planner|realm_variant|/realm_ws/devel|/los_ws/devel" 2>/dev/null; sleep 1; done
            sleep 3; }
trap 'cleanup; exit 130' INT TERM

REPEATS=${REPEATS:-1}
SUMMARY_LINES=()
for V in $VARIANTS; do
 for K in $(seq 1 $REPEATS); do
  OUT=$RES/${V}_run$K; rm -rf "$OUT"; mkdir -p "$OUT"
  echo "[demo] ===== variant: $V run $K/$REPEATS ====="
  T0=$(date +%s)
  ok=0
  for ATTEMPT in 1 2; do   # gzserver occasionally segfaults while spawning the robots: retry once
    roslaunch -p "${ROS_MASTER_URI##*:}" /los_ws/docker/realm_demo.launch world_name:=$WORLD exp_suffix:=$SUFFIX \
        enable_mst:=$ENABLE_MST save_folder:=$OUT > "$OUT/sim.log" 2>&1 &
    # wait until every robot publishes its visible region (gzserver + lasers + pub_flipped_convexhull up)
    for i in $(seq 1 30); do
      sleep 3
      if timeout 5 rostopic echo -n1 /robot_4/vertices_convexhull >/dev/null 2>&1 && \
         timeout 5 rostopic echo -n1 /robot_1/vertices_convexhull >/dev/null 2>&1; then ok=1; break; fi
      grep -q "gazebo-2] process has died" "$OUT/sim.log" && break
    done
    [ $ok -eq 1 ] && break
    echo "[demo] simulator did not come up (attempt $ATTEMPT)"; grep -a "has died\|Segmentation" "$OUT/sim.log" | head -3
    cp "$OUT/sim.log" "$OUT/sim_failed_attempt$ATTEMPT.log"; cleanup
  done
  if [ $ok -ne 1 ]; then SUMMARY_LINES+=("$V run$K: FAIL outcome=simulator_failed"); continue; fi
  echo "[demo] simulator up after $(( $(date +%s) - T0 )) s; waiting 15 s for FAR planners"
  sleep 15
  python3 /los_ws/docker/realm_variant.py --variant $V > "$OUT/controller.log" 2>&1 &
  CPID=$!
  sleep 8
  rostopic pub /stop std_msgs/Bool false -r 1 > /dev/null 2>&1 &
  python3 /los_ws/docker/realm_monitor.py --world "$WORLD_FILE" --task "$TASK_FILE" --out "$OUT/summary.json" \
      --timeout $TIMEOUT 2>&1 | tee "$OUT/monitor.log" | grep --line-buffered "\[monitor\]"
  kill -INT $CPID 2>/dev/null; sleep 4
  cleanup
  # controller outcome: its atexit handler prints "navigation success: True|False" and the
  # time at which it stopped; it stops either when all targets are reached (success) or when
  # its own (laser-based) LoS graph becomes disconnected.
  python3 - "$OUT" "$V run$K" > "$OUT/result.txt" <<'EOF'
import json, re, sys
out, name = sys.argv[1], sys.argv[2]
s = json.load(open(out + "/summary.json"))
log = open(out + "/controller.log", errors="replace").read()
succ = "navigation success: True" in log
crash = "Traceback" in log
if succ:
    outcome = "success"
elif crash:
    outcome = "crash"
elif s["end_reason"] == "controller_stopped":
    outcome = "controller_detected_disconnection"
else:
    outcome = "timeout"
ok = succ and s["robots_reached_target"] == 4 and (s["gt_los_connected_fraction"] or 0) >= 0.95
print(f"{name}: {'PASS' if ok else 'FAIL'} outcome={outcome} reached_target={s['robots_reached_target']}/4 "
      f"gt_LoS_connected={s['gt_los_connected_fraction']} first_gt_disc={s['gt_first_disconnection_s']} "
      f"lambda2_min={s['lambda2_min']} lambda2_mean={s['lambda2_mean']} sim_time={s['sim_time_s']}s "
      f"path_len={s['path_length_m']} min_dist={s['min_dist_to_target']}")
EOF
  L=$(cat "$OUT/result.txt"); SUMMARY_LINES+=("$L")
  echo "[demo] $L"
 done
done
echo "[demo] ===== summary ====="
for L in "${SUMMARY_LINES[@]}"; do echo "[demo] $L"; done
# PASS: at least half of the Realm runs (or of all runs, if realm was not selected) are PASS
SEL=realm; echo " $VARIANTS " | grep -q " realm " || SEL=""
N=0; P=0
for L in "${SUMMARY_LINES[@]}"; do
  case "$L" in ${SEL}*) N=$((N+1)); case "$L" in *": PASS "*) P=$((P+1));; esac;; esac
done
echo "[demo] ${SEL:-all} runs passed: $P/$N"
if [ $N -gt 0 ] && [ $((2*P)) -ge $N ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
