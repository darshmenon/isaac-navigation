#!/bin/bash
# Isaac scene (Jetbot, lidar, RGB-D camera) + SLAM Toolbox + Nav2 + a longer route + RTAB-Map and a small visual odometry on the camera. Stops only what it started.
# Usage: ISAAC_PY=/path/to/isaac/python RENDER_ENV=<environment usd or url> ./run_nav_test.sh OUTDIR
H=$(cd "$(dirname "$0")" && pwd); O=$(realpath -m "${1:-out}"); mkdir -p $O; cd $O
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89} RMW_IMPLEMENTATION=rmw_fastrtps_cpp OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1
PKG=$(${ISAAC_PY:-python} -c "import isaacsim, os; print(os.path.dirname(isaacsim.__file__))")
pids=()
( export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$PKG/exts/isaacsim.ros2.bridge/humble/lib; exec ${ISAAC_PY:-python} $H/nav_ros2_scene.py --seconds ${SECONDS_TOTAL:-1500} ) > isaac.log 2>&1 & pids+=($!)
sleep ${ISAAC_WAIT:-150}
source /opt/ros/humble/setup.bash
python3 $H/make_nav2_params.py > /dev/null
ros2 run tf2_ros static_transform_publisher 0.0 0 0.12 0 0 0 base_link laser --ros-args -p use_sim_time:=true > tf1.log 2>&1 & pids+=($!)
ros2 run tf2_ros static_transform_publisher 0.08 0 0.10 -1.5708 0 -1.5708 base_link camera_color --ros-args -p use_sim_time:=true > tf2.log 2>&1 & pids+=($!)
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=$H/slam_params.yaml > slam.log 2>&1 & pids+=($!)
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:=$O/nav2_params_isaac.yaml autostart:=true > nav2.log 2>&1 & pids+=($!)
sleep 25; ros2 topic list > topics.txt 2>&1
ros2 launch rtabmap_launch rtabmap.launch.py rtabmap_args:="--delete_db_on_start" rgb_topic:=/camera/color/image_raw depth_topic:=/camera/depth/image_raw camera_info_topic:=/camera/color/camera_info frame_id:=base_link odom_topic:=/odom approx_sync:=true use_sim_time:=true rviz:=false rtabmapviz:=false visual_odometry:=false database_path:=$O/rtabmap.db > rtabmap.log 2>&1 & pids+=($!)
python3 $H/vo_orb.py $O/vo_path.csv --seconds 900 > vo.log 2>&1 & pids+=($!)
timeout 2300 python3 $H/send_route.py --size ${ROUTE:-6} > route.log 2>&1
ros2 run nav2_map_server map_saver_cli -f $O/map --ros-args -p use_sim_time:=true > map_saver.log 2>&1
kill ${pids[@]} 2>/dev/null; sleep 5; echo finished
