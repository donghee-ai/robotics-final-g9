"""R4 sim teleop clip (run_teleop_test.sh with --capture-dir captures/<id> --video-fps 10 --video-cam cell):
cell camera frames + live plot of the fake-leader target vs the Isaac SO-101 joint (shoulder_pan, gripper), /so101/mode,
and the test events. Frames are 0.1 s of SIM time; the leader and teleop node run on WALL time, and recording slows the
sim below real time, so each frame is placed on the wall clock by its file mtime and the speed-up is printed on screen.
usage: setup/isaac_python.sh tools/make_teleop_clip.py <id>
"""
import csv, glob, math, os, re, sys
import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

tid = sys.argv[1]
root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
res, cap = os.path.join(root, "results"), os.path.join(root, "captures", tid)
F = "/usr/share/fonts/truetype/nanum/NanumSquareRoundB.ttf"
f_big, f_mid, f_small = ImageFont.truetype(F, 28), ImageFont.truetype(F, 22), ImageFont.truetype(F, 17)

lead = [(float(r["wall"]), float(r["shoulder_pan"]), -10 + 110 * float(r["gripper"]) / 100)  # same map as so101_teleop
        for r in csv.DictReader(open(os.path.join(res, f"{tid}_leader.csv")))]
arm, modes = [], []
for r in csv.DictReader(open(os.path.join(res, f"{tid}_joints.csv"))):
    if r["kind"] == "state":
        arm.append((float(r["wall"]), math.degrees(float(r["shoulder_pan"])), math.degrees(float(r["gripper"]))))
    elif r["kind"] == "mode":
        modes.append((float(r["wall"]), r["mode"]))

def log_events(name, pats):
    out = []
    for line in open(os.path.join(res, f"{tid}_{name}.log")):
        m = re.match(r"\[\w+\] \[([\d.]+)\].*?\]: (.*)", line)
        if m:
            for pat, txt in pats:
                if re.search(pat, m.group(2)):
                    out.append((float(m.group(1)), txt))
    return out
events = sorted(log_events("teleop", [(r"waiting for leader", "teleop 노드 시작 → /so101/mode = teleop"),
                                      (r"no leader packet", "leader 패킷 0.3 s 없음 → 마지막 목표 유지"),
                                      (r"stream back", "leader 다시 연결 → 추종 재개")])
                + log_events("waypoints", [(r"load_cmd ignored", "teleop 중 적재 명령 → 거부"),
                                           (r"mode -> waypoint", "teleop 종료 → mode = waypoint"),
                                           (r"pick-and-place started", "적재 명령 → 경로점 Pick-and-Place 시작"),
                                           (r"grasp check.*held", "집기 확인: gripper 4.7° → 물고 있음"),
                                           (r"finished", "적재 완료 → /mission/loaded true")]))
t0 = events[0][0]
frames = sorted(glob.glob(os.path.join(cap, "video", "*.png")))
walls = [os.path.getmtime(p) for p in frames]
keep = [i for i, w in enumerate(walls) if t0 - 1.0 <= w <= events[-1][0] + 1.5]
speed = (walls[keep[-1]] - walls[keep[0]]) / ((len(keep) - 1) / 10.0)  # wall seconds per sim second shown

def last(series, t, default=None):
    v = default
    for row in series:
        if row[0] > t:
            break
        v = row
    return v

def plot(d, box, title, k, w, lo, hi):
    x0, y0, x1, y1 = box
    d.rectangle(box, fill=(28, 28, 34), outline=(90, 90, 100))
    d.text((x0 + 8, y0 + 4), title, font=f_small, fill="white")
    span = 8.0
    def pts(series):
        return [(x1 - (w - s[0]) / span * (x1 - x0), y1 - 6 - (min(max(s[k], lo), hi) - lo) / (hi - lo) * (y1 - y0 - 34))
                for s in series if w - span <= s[0] <= w]
    for series, col in ((lead, (255, 200, 60)), (arm, (90, 220, 255))):
        seg = [s for s in series if w - span <= s[0] <= w]
        run = []
        for prev, cur in zip([None] + seg, seg):
            if prev is not None and cur[0] - prev[0] > 0.3:  # no packets (leader paused): break the line, don't bridge it
                if len(run) > 1:
                    d.line(pts(run), fill=col, width=3)
                run = []
            run.append(cur)
        if len(run) > 1:
            d.line(pts(run), fill=col, width=3)

W, H = 1280, 720
out_path = os.path.join(cap, f"{tid}_teleop.mp4")
out = imageio.get_writer(out_path, fps=10, codec="libx264", quality=8, macro_block_size=8)
for i in keep:
    w = walls[i]
    canvas = Image.new("RGB", (W, H), (18, 18, 22))
    canvas.paste(Image.open(frames[i]).convert("RGB").resize((800, 450)), (0, 80))
    d = ImageDraw.Draw(canvas)
    d.text((16, 10), "R4 원격조작 시뮬 시험: leader(가짜 신호, UDP) → so101_teleop → Isaac SO-101", font=f_mid, fill="white")
    d.text((16, 44), f"실제 시간 {w - t0:5.1f} s   화면 약 {speed:.1f}배속 (녹화 부하로 시뮬이 실시간보다 느림), 무편집",
           font=f_small, fill=(190, 190, 190))
    plot(d, (812, 80, 1270, 290), "shoulder_pan (°)  노랑 = leader 목표, 파랑 = 시뮬 팔", 1, w, -80, 80)
    plot(d, (812, 300, 1270, 530), "gripper (°)", 2, w, -15, 105)
    md = last(modes, w)
    d.text((16, 545), f"/so101/mode = {md[1] if md else 'waypoint'}", font=f_big, fill="white")
    pkt = last(lead, w)
    live = pkt is not None and w - pkt[0] < 0.3
    d.text((560, 550), "leader 수신 중" if live else "leader 신호 없음", font=f_mid, fill=(120, 230, 120) if live else (200, 200, 200))
    ev = [txt for te, txt in events if te <= w]
    for k, txt in enumerate(ev[-4:]):
        d.text((16, 590 + k * 30), txt, font=f_small, fill=(255, 220, 120))
    out.append_data(np.asarray(canvas))
out.close()
print("wrote", out_path, len(keep), "frames", f"{len(keep) / 10:.1f} s, speed-up {speed:.2f}x vs wall clock")
