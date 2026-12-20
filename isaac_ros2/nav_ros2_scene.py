"""A Jetbot with a 2D lidar and an RGB-D camera in an Isaac Sim world, talking ROS 2 through Isaac's bridge:
publishes /clock, /scan, /odom, tf (odom -> base_link), camera RGB, depth and camera_info; takes /cmd_vel.
Run with the Isaac Sim python (see run_nav_test.sh):  python nav_ros2_scene.py [--seconds 1500] [--env ENV_USD_PATH_OR_URL]
Nothing is planned here: Nav2 and SLAM run outside Isaac and only use these topics."""
import argparse, os
p = argparse.ArgumentParser(); p.add_argument("--seconds", type=float, default=1500.0); p.add_argument("--env", default=os.environ.get("RENDER_ENV", "")); p.add_argument("--no-lidar", action="store_true")
args, _ = p.parse_known_args()
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "create_new_stage": False, "width": 1280, "height": 720})
import numpy as np, time
import omni.graph.core as og, omni.usd, omni.kit.commands
from isaacsim.core.utils import extensions
extensions.enable_extension("isaacsim.ros2.bridge"); app.update()
from pxr import UsdGeom, Gf
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.nucleus import get_assets_root_path
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.sensors.camera import Camera
world = World(stage_units_in_meters=1.0); world.scene.add_default_ground_plane(); stage = omni.usd.get_context().get_stage()
if args.env: add_reference_to_stage(usd_path=args.env, prim_path="/World/Env")
add_reference_to_stage(usd_path=get_assets_root_path() + "/Isaac/Robots/Jetbot/jetbot.usd", prim_path="/World/Jetbot")
xf = UsdGeom.Xformable(stage.GetPrimAtPath("/World/Jetbot")); xf.ClearXformOpOrder(); xf.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.05))
CH = "/World/Jetbot/chassis"
cam = Camera(prim_path=CH + "/rgbd_cam", resolution=(640, 480), position=np.array([0.08, 0.0, 0.10]), orientation=euler_angles_to_quat(np.array([0.0, 0.0, 0.0]), degrees=True), frequency=15)
cam.initialize(); cam.set_clipping_range(0.05, 30.0)
if not args.no_lidar:
    ok, lidar = omni.kit.commands.execute("IsaacSensorCreateRtxLidar", path="/lidar", parent=CH, config="Example_Rotary_2D", translation=(0.0, 0.0, 0.12), orientation=Gf.Quatd(1, 0, 0, 0))
    LIDAR = CH + "/lidar"
world.reset()
K = og.Controller.Keys
nodes = [("tick", "omni.graph.action.OnPlaybackTick"), ("ctx", "isaacsim.ros2.bridge.ROS2Context"), ("simtime", "isaacsim.core.nodes.IsaacReadSimulationTime"), ("clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
    ("twist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"), ("diff", "isaacsim.robot.wheeled_robots.DifferentialController"), ("artic", "isaacsim.core.nodes.IsaacArticulationController"),
    ("bl", "omni.graph.nodes.BreakVector3"), ("ba", "omni.graph.nodes.BreakVector3"), ("odomc", "isaacsim.core.nodes.IsaacComputeOdometry"), ("odomp", "isaacsim.ros2.bridge.ROS2PublishOdometry"), ("tf", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
    ("rp", "isaacsim.core.nodes.IsaacCreateRenderProduct"), ("rgb", "isaacsim.ros2.bridge.ROS2CameraHelper"), ("depth", "isaacsim.ros2.bridge.ROS2CameraHelper"), ("info", "isaacsim.ros2.bridge.ROS2CameraHelper")]
conn = [("tick.outputs:tick", "clock.inputs:execIn"), ("tick.outputs:tick", "twist.inputs:execIn"), ("tick.outputs:tick", "artic.inputs:execIn"), ("tick.outputs:tick", "odomc.inputs:execIn"), ("tick.outputs:tick", "rp.inputs:execIn"),
    ("simtime.outputs:simulationTime", "clock.inputs:timeStamp"), ("ctx.outputs:context", "clock.inputs:context"), ("ctx.outputs:context", "twist.inputs:context"),
    ("twist.outputs:execOut", "diff.inputs:execIn"), ("twist.outputs:linearVelocity", "bl.inputs:tuple"), ("twist.outputs:angularVelocity", "ba.inputs:tuple"), ("bl.outputs:x", "diff.inputs:linearVelocity"), ("ba.outputs:z", "diff.inputs:angularVelocity"),
    ("twist.outputs:execOut", "artic.inputs:execIn"), ("diff.outputs:velocityCommand", "artic.inputs:velocityCommand"),
    ("odomc.outputs:execOut", "odomp.inputs:execIn"), ("odomc.outputs:execOut", "tf.inputs:execIn"), ("simtime.outputs:simulationTime", "odomp.inputs:timeStamp"), ("simtime.outputs:simulationTime", "tf.inputs:timeStamp"),
    ("ctx.outputs:context", "odomp.inputs:context"), ("ctx.outputs:context", "tf.inputs:context"),
    ("odomc.outputs:angularVelocity", "odomp.inputs:angularVelocity"), ("odomc.outputs:linearVelocity", "odomp.inputs:linearVelocity"), ("odomc.outputs:orientation", "odomp.inputs:orientation"), ("odomc.outputs:position", "odomp.inputs:position"),
    ("odomc.outputs:orientation", "tf.inputs:rotation"), ("odomc.outputs:position", "tf.inputs:translation"),
    ("rp.outputs:execOut", "rgb.inputs:execIn"), ("rp.outputs:execOut", "depth.inputs:execIn"), ("rp.outputs:execOut", "info.inputs:execIn"),
    ("rp.outputs:renderProductPath", "rgb.inputs:renderProductPath"), ("rp.outputs:renderProductPath", "depth.inputs:renderProductPath"), ("rp.outputs:renderProductPath", "info.inputs:renderProductPath"),
    ("ctx.outputs:context", "rgb.inputs:context"), ("ctx.outputs:context", "depth.inputs:context"), ("ctx.outputs:context", "info.inputs:context")]
vals = [("twist.inputs:topicName", "cmd_vel"), ("diff.inputs:wheelRadius", 0.03), ("diff.inputs:wheelDistance", 0.1125), ("diff.inputs:maxLinearSpeed", 0.5),
    ("artic.inputs:targetPrim", "/World/Jetbot"), ("artic.inputs:jointNames", ["left_wheel_joint", "right_wheel_joint"]),
    ("odomc.inputs:chassisPrim", "/World/Jetbot/chassis"), ("odomp.inputs:odomFrameId", "odom"), ("odomp.inputs:chassisFrameId", "base_link"), ("odomp.inputs:topicName", "odom"),
    ("tf.inputs:parentFrameId", "odom"), ("tf.inputs:childFrameId", "base_link"), ("tf.inputs:topicName", "tf"),
    ("rp.inputs:cameraPrim", CH + "/rgbd_cam"), ("rp.inputs:width", 640), ("rp.inputs:height", 480),
    ("rgb.inputs:type", "rgb"), ("rgb.inputs:topicName", "camera/color/image_raw"), ("rgb.inputs:frameId", "camera_color"),
    ("depth.inputs:type", "depth"), ("depth.inputs:topicName", "camera/depth/image_raw"), ("depth.inputs:frameId", "camera_color"),
    ("info.inputs:type", "camera_info"), ("info.inputs:topicName", "camera/color/camera_info"), ("info.inputs:frameId", "camera_color")]
if not args.no_lidar:
    nodes += [("rpl", "isaacsim.core.nodes.IsaacCreateRenderProduct"), ("scan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper")]
    conn += [("tick.outputs:tick", "rpl.inputs:execIn"), ("rpl.outputs:execOut", "scan.inputs:execIn"), ("rpl.outputs:renderProductPath", "scan.inputs:renderProductPath"), ("ctx.outputs:context", "scan.inputs:context")]
    vals += [("rpl.inputs:cameraPrim", LIDAR), ("rpl.inputs:width", 1), ("rpl.inputs:height", 1), ("scan.inputs:type", "laser_scan"), ("scan.inputs:topicName", "scan"), ("scan.inputs:frameId", "laser")]
og.Controller.edit({"graph_path": "/ActionGraph", "evaluator_name": "execution"}, {K.CREATE_NODES: nodes, K.CONNECT: conn, K.SET_VALUES: vals})
t0 = time.time(); n = 0
while app.is_running() and time.time() - t0 < args.seconds:
    world.step(render=True); n += 1
    if n % 600 == 0: print("steps", n, flush=True)
print("done", n); app.close()
