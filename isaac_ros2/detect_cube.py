"""Finds a coloured cube in an RGB image with OpenCV (colour threshold) and, with a depth image, gives its position in the camera frame.
python3 detect_cube.py rgb.png [depth.npy] [--color red|green|blue|yellow]      Prints pixel centre, and metres if depth and intrinsics are given by --fx --fy --cx --cy."""
import sys, numpy as np, cv2
img = cv2.imread(sys.argv[1]); hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
col = sys.argv[sys.argv.index("--color") + 1] if "--color" in sys.argv else "red"
rng = {"red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))], "green": [((40, 80, 50), (85, 255, 255))], "blue": [((100, 120, 50), (130, 255, 255))], "yellow": [((20, 120, 100), (35, 255, 255))]}[col]
mask = sum(cv2.inRange(hsv, np.array(a), np.array(b)) for a, b in rng); cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
cs = [c for c in cs if cv2.contourArea(c) > 80]
if not cs: print("no", col, "object found"); sys.exit(1)
c = max(cs, key=cv2.contourArea); M = cv2.moments(c); u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]; print("pixel", round(u, 1), round(v, 1), "area", int(cv2.contourArea(c)))
if len(sys.argv) > 2 and sys.argv[2].endswith(".npy") and "--fx" in sys.argv:
    g = lambda k: float(sys.argv[sys.argv.index(k) + 1]); d = np.load(sys.argv[2]); z = float(np.nanmedian(d[int(v) - 2:int(v) + 3, int(u) - 2:int(u) + 3]))
    print("camera frame m", round((u - g("--cx")) * z / g("--fx"), 3), round((v - g("--cy")) * z / g("--fy"), 3), round(z, 3))
