#!/bin/bash
# shot_test.sh <drone file> <opening> <side cm> <up cm> [standoff m]: vehicle dropped in front of an opening, no control, fires as it sinks
D=$(cd "$(dirname "$0")" && pwd); C=c3; DF=$1; L=shot_$(basename $1 .scn)_$2_$3_$4; O=$D/out/$L; rm -rf $O; mkdir -p $O
export HERE=$D ROS_DOMAIN_ID=151 DISPLAY=${DISPLAY:-:0}
python3 - "$@" > $O/sim.yaml <<'P'
import sys, math, os, numpy as np
sys.path.insert(0, os.environ["HERE"]); import board
df, op, s, u = sys.argv[1], sys.argv[2], float(sys.argv[3])/100, float(sys.argv[4])/100; k = float(sys.argv[5]) if len(sys.argv) > 5 else .5
c, n, R, _ = board.openings("c3")[op]; yaw = math.atan2(-n[1], -n[0]); a, b = math.cos(yaw), math.sin(yaw)
tube = c + n*k + R[:, 1]*s + np.array([0, 0, -u]); T = (.533, .028, .116)
p = tube - np.array([a*T[0]-b*T[1], b*T[0]+a*T[1], T[2]])
for l in open(os.path.expanduser(os.environ.get("SIM_WS", "~/ros2_ws") + "/install/stonefish_sim/share/stonefish_sim/config/robosub_config.yaml")):
    if not l.startswith(("drone_position", "drone_orientation", "drone_file")): print(l, end="")
print(f'\ndrone_position: "{p[0]} {p[1]} {p[2]}"\ndrone_orientation: "0.0 0.0 {yaw}"\ndrone_file: {df}')
P
sed "s#@COURSE@#$D/courses/$C#" $D/courses/robosub.scn > $O/robosub.scn
source ${WS:-~/ros2_ws_gtsam}/install_s/setup.bash 2>/dev/null
setsid ros2 launch stonefish_sim vortex_sim_launch.py drone:=nautilus scenario:=$O/robosub scenario_config_override:=$O/sim.yaml landmarks_profile:=none rendering_quality:=low window_res_x:=640 window_res_y:=360 mock_odom:=false keyboard_joy:=false > $O/sim.log 2>&1 &
P=$!
timeout 60 python3 $D/shot_test.py $O $C > $O/t.log 2>&1
kill -INT -$P; sleep 3; kill -TERM -$P 2>/dev/null; sleep 1; kill -KILL -$P 2>/dev/null
python3 - $O $C <<'P'
import sys, re, json, os, numpy as np
sys.path.insert(0, os.environ["HERE"]); import board
o, c = sys.argv[1:]; log = re.sub(r"\x1b\[[0-9;]*m", "", open(o+"/sim.log").read())
V = lambda s: np.array(list(map(float, s.split(","))))
S = [V(x) for x in re.findall(r"torpedo: fired from \(([^)]+)\)", log)]; E = [V(x) for x in re.findall(r"torpedo: 2 s after the shot at \(([^)]+)\)", log)]
for s, e, q in zip(S, E, json.load(open(o+"/shot_poses.json"))):
    x, y, z, w = q[3:]; d = np.array([1-2*(y*y+z*z), 2*(x*y+z*w), 2*(x*z-y*w)]); m = board.miss(c, s, d); cc, n, R, _ = board.openings(c)[m[1]]
    print(f"{os.path.basename(o)[5:]:34} {m[1]:13} miss {m[0]*100:4.1f} cm of {m[5]*100:.1f} (side {m[2]*100:+.1f} vert {m[3]*100:+.1f}) flight {m[4]:.2f}  {'THROUGH' if (e-cc)@n < 0 else 'blocked'}  end {((e-cc)@n):+.2f}")
P
