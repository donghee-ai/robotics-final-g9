"""Screenshot the Isaac Sim window on the fm desktop every <period> s. usage: python gui_shots.py <outdir> <count> <period>"""
import os, re, subprocess, sys, time
import mss
from PIL import Image
out, count, period = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
os.makedirs(out, exist_ok=True)
def isaac_geom():
    tree = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
    best = None
    for line in tree.splitlines():
        if "Isaac Sim" in line:
            m = re.search(r"(\d+)x(\d+)\+(-?\d+)\+(-?\d+)\s+\+(-?\d+)\+(-?\d+)", line)
            if m:
                w, h, ax, ay = int(m.group(1)), int(m.group(2)), int(m.group(5)), int(m.group(6))
                if best is None or w * h > best[0] * best[1]:
                    best = (w, h, ax, ay)
    return best
with mss.mss() as sct:
    for i in range(count):
        g = isaac_geom()
        mon = {"left": g[2], "top": g[3], "width": g[0], "height": g[1]} if g else sct.monitors[1]
        shot = sct.grab(mon)
        Image.frombytes("RGB", shot.size, shot.rgb).save(os.path.join(out, f"gui_{i:02d}.png"))
        print("shot", i, "window" if g else "full screen", mon, flush=True)
        time.sleep(period)
