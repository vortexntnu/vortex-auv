"""sway.py <course> <metres> [period s]: courses/<course>s, the same course with the whole slalom swinging
sideways that far to each side (and a third of it along the rows), as if it hangs in moving water.
All its posts move together: they are one object per colour in the model. The simulator gives a moving
model one solid hull around all of it, so it cannot be bumped into: crash_live.py still counts contacts
from the real shape, but the vehicle is not stopped by a post.
"""

import math
import os
import re
import shutil
import sys

C = os.path.dirname(os.path.abspath(__file__)) + "/courses/"
c, amp, T = (
    sys.argv[1],
    float(sys.argv[2]),
    float(sys.argv[3]) if len(sys.argv) > 3 else 8.0,
)
shutil.copytree(C + c, C + c + "s", dirs_exist_ok=True)
f = C + c + "s/robosub_course.scn"
s = open(f).read()
n = 0


def moving(m):
    global n
    b = m[0]
    if 'name="slalom_triple' not in b.split("\n")[0]:
        return b
    n += 1
    xyz, rpy = re.search(r'<world_transform xyz="([^"]+)" rpy="([^"]+)"', b).groups()
    x, y, z = map(float, xyz.split())
    yaw = float(rpy.split()[2])
    keys = ""
    for k in range(33):
        a = 2 * math.pi * k / 32
        side, along = amp * math.sin(a), amp / 3 * math.sin(2 * a)
        keys += f'      <keypoint time="{T * k / 32:.4f}" xyz="{x + along * math.cos(yaw) - side * math.sin(yaw):.5f} {y + along * math.sin(yaw) + side * math.cos(yaw):.5f} {z}" rpy="{rpy}"/>\n'
    b = b.replace("<static ", "<animated ", 1)
    sensor = (
        (
            '    <sensor name="slalom_sway" type="odometry" rate="10.0">\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
            '      <ros_publisher topic="/nautilus/slalom_sway"/>\n    </sensor>\n'
        )
        if "blackmat" in b
        else ""
    )
    # world_transform stays as the place it swings around: the simulator skips it, the checks read it
    return b.replace(
        "  </static>",
        f'    <trajectory type="pwl" playback="repeat">\n{keys}    </trajectory>\n{sensor}  </animated>',
    )


s = re.sub(r"  <static name=.*?</static>", moving, s, flags=re.S)
open(f, "w").write(s)
print(f"{c}s: {n} objects swing {amp} m, {T} s")
