#!/bin/bash
# push_test.sh <drone file, from sim/drones or the sim's own>: speed against thrust, no controller
D=$(cd "$(dirname "$0")" && pwd); L=push_$(basename $1 .scn); O=$D/out/$L; mkdir -p $O; export ROS_DOMAIN_ID=152 DISPLAY=${DISPLAY:-:0}
F=$1; [ -f $D/drones/$1 ] && F=$(realpath -s --relative-to=${SIM_WS:=$HOME/ros2_ws}/install/stonefish_sim/share/stonefish_sim/drones $D/drones/$1)
grep -v "^drone_\(position\|orientation\|file\)" ${SIM_WS:-$HOME/ros2_ws}/install/stonefish_sim/share/stonefish_sim/config/robosub_config.yaml > $O/sim.yaml
printf '\ndrone_position: "%s"\ndrone_orientation: "0.0 0.0 0.0"\ndrone_file: %s\n' "${START:-4.0 -4.0 1.0}" $F >> $O/sim.yaml
sed "s#@COURSE@#$D/courses/c3#" $D/courses/robosub.scn > $O/robosub.scn
source ${WS:-~/ros2_ws_gtsam}/install_s/setup.bash 2>/dev/null
setsid ros2 launch stonefish_sim vortex_sim_launch.py drone:=nautilus scenario:=$O/robosub scenario_config_override:=$O/sim.yaml landmarks_profile:=none rendering_quality:=low window_res_x:=640 window_res_y:=360 mock_odom:=false keyboard_joy:=false > $O/sim.log 2>&1 &
P=$!; echo "== $1"; timeout 150 python3 $D/push_test.py
kill -INT -$P; sleep 3; kill -TERM -$P 2>/dev/null; sleep 1; kill -KILL -$P 2>/dev/null
