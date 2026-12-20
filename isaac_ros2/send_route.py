"""Sends Nav2 a longer route as waypoints (a loop of about 25 m) and prints each result; writes route_result.json.
python3 send_route.py [--size 6]      Needs Nav2 and the Isaac scene running (run_nav_test.sh)."""
import json, math, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
size = float(sys.argv[sys.argv.index("--size") + 1]) if "--size" in sys.argv else 6.0
rclpy.init(); nav = BasicNavigator()
def pose(x, y, yaw):
    q = PoseStamped(); q.header.frame_id = "map"; q.header.stamp = nav.get_clock().now().to_msg(); q.pose.position.x = float(x); q.pose.position.y = float(y)
    q.pose.orientation.z = math.sin(yaw / 2); q.pose.orientation.w = math.cos(yaw / 2); return q
nav.waitUntilNav2Active(navigator="bt_navigator", localizer="bt_navigator"); time.sleep(10)  # wait until Nav2 is active, then let SLAM publish the first map and the map to odom transform
pts = [(size, 0, 0), (size, size, math.pi / 2), (0, size, math.pi), (0, 0, -math.pi / 2), (size, size, 0)]
res = []; length = 0.0; last = (0, 0)
for x, y, yaw in pts:
    nav.goToPose(pose(x, y, yaw)); t0 = time.time()
    while not nav.isTaskComplete():
        if time.time() - t0 > 420: nav.cancelTask(); break
        time.sleep(1)
    r = nav.getResult(); ok = r == TaskResult.SUCCEEDED; res.append({"goal": [x, y], "ok": ok, "seconds": round(time.time() - t0, 1)}); print((x, y), "ok" if ok else str(r), flush=True)
    if ok: length += math.hypot(x - last[0], y - last[1]); last = (x, y)
json.dump({"goals": res, "reached": sum(r["ok"] for r in res), "of": len(res), "straight_line_m_of_reached_legs": round(length, 1)}, open("route_result.json", "w")); rclpy.shutdown()
