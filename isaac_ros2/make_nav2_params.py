"""Writes nav2_params_isaac.yaml from the Nav2 default parameters: simulation time, a small round robot, lidar on /scan, slow speeds.  python3 make_nav2_params.py"""
import yaml, os
src = "/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml"; d = yaml.safe_load(open(src))
def walk(o):
    if isinstance(o, dict):
        for k, v in list(o.items()):
            if k == "use_sim_time": o[k] = True
            elif k == "robot_radius": o[k] = 0.12
            elif k == "observation_sources": o[k] = "scan"
            elif k == "scan" and isinstance(v, dict): v["topic"] = "/scan"
            walk(o[k])
    elif isinstance(o, list):
        for x in o: walk(x)
walk(d)
fp = d["controller_server"]["ros__parameters"]["FollowPath"]; fp["max_vel_x"] = 0.3; fp["max_speed_xy"] = 0.3; fp["max_vel_theta"] = 1.0; fp["min_speed_theta"] = 0.0
d["bt_navigator"]["ros__parameters"]["odom_topic"] = "/odom"
for c in ("local_costmap", "global_costmap"): d[c][c]["ros__parameters"]["robot_base_frame"] = "base_link"
g = d["global_costmap"]["global_costmap"]["ros__parameters"]  # SLAM builds the map as the robot moves, so use a rolling window around the robot instead of a fixed static map
g["rolling_window"] = True; g["width"] = 30; g["height"] = 30; g["resolution"] = 0.05; g["plugins"] = ["obstacle_layer", "inflation_layer"]; g["track_unknown_space"] = False
yaml.safe_dump(d, open("nav2_params_isaac.yaml", "w")); print("written nav2_params_isaac.yaml")
