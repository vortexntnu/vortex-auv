"""shot_test.py <out> <course>: fires every 0.7 s from wherever the vehicle is, notes true pose; judged from the sim's log"""

import json
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger

rclpy.init()
n = Node("shot_test")
st = {}
res = []
n.create_subscription(
    Odometry, "/nautilus/odom/stonefish", lambda m: st.update(m=m), 10
)
c = n.create_client(Trigger, "/nautilus/fire_torpedo")
c.wait_for_service(30)
while "m" not in st:
    rclpy.spin_once(n)
fired, end = 0, time.time() + 30
while fired < 6 and time.time() < end:
    f = c.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(n, f, timeout_sec=3)
    if f.done() and f.result().success:
        p = st["m"].pose.pose
        q = p.orientation
        res.append([p.position.x, p.position.y, p.position.z, q.x, q.y, q.z, q.w])
        fired += 1
    t = time.time() + 0.7
    while time.time() < t:
        rclpy.spin_once(n, timeout_sec=0.05)
json.dump(res, open(sys.argv[1] + "/shot_poses.json", "w"))
time.sleep(3)
