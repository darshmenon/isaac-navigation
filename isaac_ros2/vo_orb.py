"""Simple RGB-D visual odometry with OpenCV: ORB features, matching, solvePnP on depth-lifted points. Reads RGB, depth and camera_info topics, prints and saves the estimated path.
python3 vo_orb.py OUT.csv [--seconds 120]     It is a small teaching version (no loop closure, drifts), not a replacement for RTAB-Map."""
import sys, time, csv
import numpy as np, cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
out = sys.argv[1]; secs = float(sys.argv[sys.argv.index("--seconds") + 1]) if "--seconds" in sys.argv else 120.0
class VO(Node):
    def __init__(s):
        super().__init__("vo_orb"); s.K = None; s.rgb = None; s.depth = None; s.prev = None; s.pose = np.eye(4); s.path = []; s.orb = cv2.ORB_create(1500); s.bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        s.create_subscription(CameraInfo, "camera/color/camera_info", lambda m: setattr(s, "K", np.array(m.k).reshape(3, 3)), 1)
        s.create_subscription(Image, "camera/depth/image_raw", lambda m: setattr(s, "depth", np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width).copy()), 1)
        s.create_subscription(Image, "camera/color/image_raw", s.on_rgb, 1)
    def on_rgb(s, m):
        if s.K is None or s.depth is None: return
        g = cv2.cvtColor(np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[:, :, :3], cv2.COLOR_RGB2GRAY); kp, de = s.orb.detectAndCompute(g, None)
        if de is None: return
        if s.prev is not None:
            pk, pd, pdepth = s.prev; mt = s.bf.match(pd, de); P3, P2 = [], []
            for a in mt:
                u, v = pk[a.queryIdx].pt; z = pdepth[int(v), int(u)]
                if np.isfinite(z) and 0.2 < z < 20: P3.append([(u - s.K[0, 2]) * z / s.K[0, 0], (v - s.K[1, 2]) * z / s.K[1, 1], z]); P2.append(kp[a.trainIdx].pt)
            if len(P3) > 25:
                ok, rv, tv, inl = cv2.solvePnPRansac(np.array(P3, np.float32), np.array(P2, np.float32), s.K, None, reprojectionError=3.0)
                if ok and inl is not None and len(inl) > 20:
                    R, _ = cv2.Rodrigues(rv); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = tv.ravel(); s.pose = s.pose @ np.linalg.inv(T); s.path.append((time.time(), *s.pose[:3, 3]))
        s.prev = (kp, de, s.depth)
rclpy.init(); n = VO(); t0 = time.time()
while time.time() - t0 < secs: rclpy.spin_once(n, timeout_sec=0.2)
with open(out, "w") as f: w = csv.writer(f); w.writerow(["t", "x", "y", "z"]); w.writerows(n.path)
print("poses", len(n.path), "final xyz", np.round(n.pose[:3, 3], 2) if n.path else None); rclpy.shutdown()
