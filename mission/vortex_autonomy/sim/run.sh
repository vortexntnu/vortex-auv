#!/bin/bash
# run.sh <label> <course> [detections] [drift]: the mission in Stonefish, everything in out/<label>/
#   detections: none | realistic | unstable | erratic     drift: none | realistic | stim300 | degraded | worst
# Env: WS the workspace with the controller and waypoint manager, SIM_WS the one with the simulator
#      TASKS="gate slalom ..."  START="x y yaw_deg"  SEED  MISSION_TIMEOUT
#      AUTONOMY=<another build of the program>, by default the one installed in this workspace
#      MOTION=path a smooth path instead of the waypoint manager (use with FF=1)
#      FOX=0 no Foxglove bridge
#      FF=1 the controller also follows the reference's velocity
# One at a time: two simulators on one machine lag.
L=${1:?label}; DOM=150; COURSE=${2:?course}; SPAWN=-; PROFILE=${3:-none}; DRIFT=${4:-none}; HULL_M=0.9,0.725,0.5; START=${START:--0.5 0.87 7}
pgrep -f stonefish_simulator >/dev/null && { echo 'a Stonefish is already running'; exit 1; }
HERE=$(cd "$(dirname "$0")" && pwd); AUTONOMY=${AUTONOMY:-$HERE/../../../../../install/vortex_autonomy/lib/vortex_autonomy/autonomy}
[ -x "$AUTONOMY" ] || { echo "no $AUTONOMY, build vortex_autonomy first"; exit 1; }
OUT=$HERE/out/$L; rm -rf "$OUT"; mkdir -p "$OUT/pkg"; cp -r $HERE/../config $OUT/pkg/; cp -L "$AUTONOMY" $OUT/pkg/autonomy; [ "${MOTION:-}" ] && sed -i "s/motion: waypoints/motion: $MOTION/" $OUT/pkg/config/robosub.yaml; S="sim_$L"
WS=${WS:-$HOME/ros2_ws_gtsam}; export SIM_WS=${SIM_WS:-$HOME/ros2_ws}
# Built against other messages the program still starts, but sends goals with garbage in them.
readelf -d "$AUTONOMY" | grep -qF "$(realpath $WS)/${INSTALL_DIR:-install_s}/vortex_msgs" || { echo "vortex_autonomy is not built against $WS, see README.md"; exit 1; }
# Start from a clean ROS environment: one sourced before would put its own packages first.
ENV="unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH; export ROS_DOMAIN_ID=$DOM SIM_WS=$SIM_WS DISPLAY=${DISPLAY:-:0}; source $WS/${INSTALL_DIR:-install_s}/setup.bash; export HULL_M=${HULL_M:-0.5,0.3,0.3}"
SP=""; [ "$SPAWN" != "-" ] && SP="spawn:=$SPAWN"
w() { local c="bash -c '$ENV; $2 2>&1 | tee $OUT/$1.log'"; if tmux has-session -t "$S" 2>/dev/null; then tmux new-window -t "$S" -n "$1" "$c"; else tmux new-session -d -s "$S" -n "$1" "$c"; fi; }
tmux kill-session -t "$S" 2>/dev/null
# Anything still alive on this domain from an earlier run (an old killswitch or
# operation mode manager) would answer this run's calls.
left() { for p in $(pgrep -f "ros2|stonefish|_node|component_container|drift_injector|python3"); do grep -qz "ROS_DOMAIN_ID=$DOM$" /proc/$p/environ 2>/dev/null && echo $p; done; }
for sig in TERM KILL; do L0=$(left); [ -z "$L0" ] && break; echo "left from an earlier run: $L0, $sig" | tee -a $OUT/cleanup.log; kill -$sig $L0 2>/dev/null; sleep 4; done
SCN=$HERE/courses/$COURSE/robosub.scn; [ -f $SCN ] || SCN=$HERE/courses/robosub.scn; sed "s#@COURSE@#$HERE/courses/$COURSE#" $SCN > $OUT/robosub.scn
CFG=$SIM_WS/install/stonefish_sim/share/stonefish_sim/config/robosub_config.yaml
if [ -n "$START" ]; then
  read SX SY SYAW <<< "$START"
  sed -e "s/^drone_position:.*/drone_position: \"$SX $SY 1.0\"/" -e "s/^drone_orientation:.*/drone_orientation: \"0.0 0.0 $(python3 -c "import math;print(math.radians($SYAW))")\"/" $CFG > $OUT/sim_config.yaml; CFG=$OUT/sim_config.yaml
fi
# DRONE_FILE: nautilus's body (stonefish_sim/drones), the next vehicle's size by default;
# nautilus.scn with HULL_M=0.9,0.725,0.5 for the old one.
DRONE_FILE=${DRONE_FILE:-nautilus.scn}
[ -f "$HERE/drones/$DRONE_FILE" ] && DRONE_FILE=$(realpath -s --relative-to=$SIM_WS/install/stonefish_sim/share/stonefish_sim/drones $HERE/drones/$DRONE_FILE)
if [ -n "$DRONE_FILE" ]; then cp $CFG $OUT/sim_drone.yaml; echo "drone_file: $DRONE_FILE" >> $OUT/sim_drone.yaml; CFG=$OUT/sim_drone.yaml; fi
w sim "ros2 launch stonefish_sim vortex_sim_launch.py drone:=nautilus scenario:=$OUT/robosub scenario_config_override:=$CFG landmarks_profile:=$PROFILE ${RENDER:-rendering_quality:=low window_res_x:=960 window_res_y:=540} $SP mock_odom:=false keyboard_joy:=false"
sleep 12; cp /tmp/nautilus_sim_premap.yaml $OUT/premap_real.yaml; cp $HERE/courses/$COURSE/truth.json $OUT/; sleep 3
w dp "ros2 launch $HERE/dp.launch.py drone:=nautilus config_type:=sim ff:=${FF:-0}"
w wm "ros2 launch waypoint_manager waypoint_manager.launch.py drone:=nautilus"
w inject "python3 $HERE/drift/drift_injector.py --ros-args --params-file $HERE/drift/$DRIFT.yaml -p odom_seed:=${SEED:-1} -p noise_seed:=${SEED:-1} -p drift_yaw_deg_per_m:=0.0 -p odom_in:=/nautilus/odom/stonefish -p landmarks_in:=/nautilus/landmarks -p landmarks_out:=/nautilus/landmarks_drift -p world_frame:=nautilus/odom -p frame_id:=nautilus/odom -p odom_seed:=${SEED:-1} ${INJECT_ARGS:-}"
w relay "ros2 run robosub_dummy_publisher sim_odom_relay_node --ros-args -r __ns:=/nautilus -p odom_in:=odom_drift -p odom_out:=odom -p pose_out:=pose -p twist_out:=twist -p odom_frame:=nautilus/odom -p base_frame:=nautilus/base_link"
sleep 5
PREMAP=${PREMAP_FILE:-${DRAWN:-$OUT/premap_real.yaml}}; cp $PREMAP $OUT/premap_used.yaml
w truth "python3 $HERE/truth.py $OUT --ros-args -r __ns:=/nautilus"
[ "${RECORD:-0}" = 1 ] && w bag "ros2 bag record -o $OUT/bag /nautilus/odom /nautilus/odom/stonefish /nautilus/landmarks_drift /nautilus/landmarks_true /tf_static"
w ev "python3 $HERE/ev.py $OUT --ros-args -r __ns:=/nautilus"
w crash "python3 $HERE/crash_live.py $OUT $COURSE --ros-args -r __ns:=/nautilus"
# foxglove_bridge on ws://localhost:8765, FOX=0 turns it off, see README.
[ "${FOX:-1}" = 1 ] && w fox "ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 address:=127.0.0.1" && w pviz "python3 $HERE/premap_viz.py $OUT/premap_used.yaml --ros-args -r __ns:=/nautilus"
sleep 5
# The container sometimes loads the reference filter and times out before the
# DP controller (launch never loads it): the vehicle then never moves.
for try in 1 2; do
  grep -q "DPAdaptBacksControllerNode" $OUT/dp.log 2>/dev/null && break
  echo "DP controller not loaded, relaunching the DP (try $try)" | tee -a $OUT/dp_restart.log
  tmux send-keys -t "$S:dp" C-c 2>/dev/null; sleep 4
  for p in $(pgrep -f "[c]omponent_container"); do grep -qz "ROS_DOMAIN_ID=$DOM$" /proc/$p/environ 2>/dev/null && kill -TERM $p; done
  tmux kill-window -t "$S:dp" 2>/dev/null; mv $OUT/dp.log $OUT/dp_failed$try.log 2>/dev/null
  w dp "ros2 launch $HERE/dp.launch.py drone:=nautilus config_type:=sim ff:=${FF:-0}"; sleep 12
done
bash -c "$ENV
until timeout 15 ros2 topic echo --once /nautilus/pose >/dev/null 2>&1; do sleep 2; done; sleep 2
timeout 20 ros2 service call /nautilus/set_killswitch vortex_msgs/srv/SetKillswitch '{killswitch_on: false}' >/dev/null
timeout 20 ros2 service call /nautilus/set_operation_mode vortex_msgs/srv/SetOperationMode '{requested_operation_mode: {operation_mode: 1}}' >/dev/null
sleep 5
[ "${SURVEY:-0}" = 1 ] && timeout 20 ros2 topic pub --times 2 -w 1 /nautilus/mission/start_survey std_msgs/msg/Empty {} > $OUT/start_survey.log 2>&1
cd $OUT/pkg; timeout ${MISSION_TIMEOUT:-900} ./autonomy --config ${CONFIG:-config/robosub.yaml} --map $OUT/premap_used.yaml --tasks ${TASKS:-gate slalom bins torpedo} --ros-args -r __ns:=/nautilus -r landmarks:=landmarks_drift > $OUT/bt.log 2>&1; echo rc=\$? >> $OUT/bt.log
[ "${SURVEY:-0}" = 1 ] && timeout 30 ros2 service call /nautilus/landmark_server/save_survey std_srvs/srv/Trigger > $OUT/save_survey.log 2>&1
ros2 topic pub --once /nautilus/ev_stop std_msgs/msg/Empty {} > /dev/null"
sleep 4
for win in pviz bag fox ev server relay inject wm dp sim; do tmux send-keys -t "$S:$win" C-c 2>/dev/null; done; sleep 4; tmux kill-session -t "$S" 2>/dev/null
for p in $(pgrep -f "[s]tonefish|[l]andmark_server_nod|[d]rift_injector|[w]aypoint_manager|[c]omponent_container|[s]im_odom_relay"); do grep -qz "ROS_DOMAIN_ID=$DOM$" /proc/$p/environ 2>/dev/null && kill -TERM $p; done
echo "$L done"
