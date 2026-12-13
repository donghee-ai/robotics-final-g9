"""Short captioned clip from a trial's saved frames: main camera (video/, 10 fps of SIM time) + one 1 Hz still camera inset,
with sim time, the trial_logger state column, the LED colour from the scene GT log, and timed captions.
Only frames written after --since are used (a re-run overwrites the first frames of an older, longer run).
usage: setup/isaac_python.sh tools/make_clip.py <trial> --since "2026-12-07 21:21" --inset duckcam --state line_status \
         --title "..." [--event "9.5=..."]... [--out name.mp4] [--fps 10]
"""
import argparse, csv, glob, os, re
from datetime import datetime
import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ap = argparse.ArgumentParser()
ap.add_argument("trial"); ap.add_argument("--since", required=True); ap.add_argument("--inset", default="duckcam")
ap.add_argument("--inset-label", default=None); ap.add_argument("--state", default="line_status")
ap.add_argument("--title", required=True); ap.add_argument("--event", action="append", default=[])
ap.add_argument("--out", default=None); ap.add_argument("--fps", type=float, default=10.0)
a = ap.parse_args()

root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
cap = os.path.join(root, "captures", a.trial)
since = datetime.strptime(a.since, "%Y-%m-%d %H:%M").timestamp()
fresh = lambda p: os.path.getmtime(p) >= since
F = "/usr/share/fonts/truetype/nanum/NanumSquareRoundB.ttf"
f_big, f_mid, f_small = ImageFont.truetype(F, 30), ImageFont.truetype(F, 22), ImageFont.truetype(F, 18)

states = [(float(r["t"]), r[a.state]) for r in csv.DictReader(open(os.path.join(root, "results", f"{a.trial}_timeline.csv")))]
leds = [(float(m.group(1)), m.group(2)) for m in
        re.finditer(r"^GT t=([\d.]+) .*? led=(\w+)", open(os.path.join(root, "sim", f"{a.trial}.log")).read(), re.M)]
events = sorted((float(e.split("=", 1)[0]), e.split("=", 1)[1]) for e in a.event)
stills = sorted((float(re.search(r"_([\d.]+)\.png$", p).group(1)), p)
                for p in glob.glob(os.path.join(cap, f"{a.inset}_*.png")) if fresh(p))

def at(series, t, default):
    v = default
    for ts, x in series:
        if ts > t:
            break
        v = x
    return v

LED_RGB = {"off": (70, 70, 70), "red": (230, 30, 30), "green": (30, 200, 60), "blue": (40, 90, 255)}
KO = {"FOLLOW": "라인 추종", "SLOW": "정지선 감속", "ARRIVED": "도킹", "SEARCH": "라인 놓침 → 제자리 탐색", "FAILED": "FAILED 정지",
      "IDLE": "대기", "WAIT_READY": "준비 확인", "DRIVING": "라인 추종 주행", "LOADING": "SO-101 적재", "DONE": "완료",
      "STOP": "실패 정지 (STOP)"}
frames = sorted(p for p in glob.glob(os.path.join(cap, "video", "*.png")) if fresh(p))
assert frames, "no frames newer than --since"
W, H = 1280, 720
out_path = os.path.join(cap, a.out or f"{a.trial}_clip.mp4")
out = imageio.get_writer(out_path, fps=a.fps, codec="libx264", quality=8, macro_block_size=8)
for fpath in frames:
    t = int(os.path.basename(fpath)[:-4]) / a.fps
    canvas = Image.new("RGB", (W, H), (18, 18, 22))
    canvas.paste(Image.open(fpath).convert("RGB").resize((853, 480)), (0, 80))
    d = ImageDraw.Draw(canvas)
    still = at(stills, t, None)
    if still:
        canvas.paste(Image.open(still).convert("RGB").resize((420, 315)), (858, 80))
    d.text((866, 86), a.inset_label or f"{a.inset} 카메라 (1초 간격)", font=f_small, fill="white", stroke_width=2, stroke_fill="black")
    d.text((16, 10), a.title, font=f_mid, fill="white")
    d.text((16, 44), f"t = {t:5.1f} s   재생 1.0× (시뮬레이션 시간), 무편집", font=f_small, fill=(190, 190, 190))
    st = at(states, t, "") or "-"
    d.text((16, 580), KO.get(st, st), font=f_big, fill="white")
    ev = [txt for te, txt in events if te <= t]
    for k, txt in enumerate(ev[-3:]):
        d.text((16, 625 + k * 30), txt, font=f_small, fill=(255, 220, 120))
    led = at(leds, t, "off")
    d.ellipse((1180, 590, 1222, 632), fill=LED_RGB.get(led, (70, 70, 70)), outline="white", width=2)
    d.text((1110, 600), "LED", font=f_mid, fill="white")
    out.append_data(np.asarray(canvas))
out.close()
print("wrote", out_path, len(frames), "frames", f"{len(frames) / a.fps:.1f} s")
