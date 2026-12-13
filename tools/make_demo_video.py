"""Demo video from a mission run: overview (left) + Duckiebot camera + cell camera (right), with sim time, mission state
and the LED colour actually shown in the scene. Frames were saved every 1/fps s of SIM time -> played at fps = 1.0x sim time.
usage: setup/isaac_python.sh tools/make_demo_video.py <trial_id> [fps]
"""
import csv, glob, os, re, sys
import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
trial, fps = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
cap = os.path.join(root, "captures", trial)
F = "/usr/share/fonts/truetype/nanum/NanumSquareRoundB.ttf"
f_big, f_mid, f_small = ImageFont.truetype(F, 30), ImageFont.truetype(F, 22), ImageFont.truetype(F, 18)
# mission state over time (trial_logger timeline) and LED over time (scene GT log, 1 s steps)
states = [(float(r["t"]), r["mission_state"]) for r in csv.DictReader(open(os.path.join(root, "results", f"{trial}_timeline.csv")))]
leds = [(float(m.group(1)), m.group(2)) for m in re.finditer(r"^GT t=([\d.]+) .*? led=(\w+)", open(os.path.join(root, "sim", f"{trial}.log")).read(), re.M)]
def at(series, t, default):
    v = default
    for ts, x in series:
        if ts > t:
            break
        v = x
    return v
LED_RGB = {"off": (70, 70, 70), "red": (230, 30, 30), "green": (30, 200, 60), "blue": (40, 90, 255)}
KO = {"WAIT_READY": "준비 확인", "DRIVING": "① 라인 추종 주행", "LOADING": "② 정지선 도킹 → SO-101 적재", "DONE": "③ 적재 완료", "STOP": "실패 정지"}
W, H = 1280, 720
out = imageio.get_writer(os.path.join(cap, f"{trial}_demo.mp4"), fps=fps, codec="libx264", quality=8, macro_block_size=8)
frames = sorted(glob.glob(os.path.join(cap, "video", "*.png")))
for fpath in frames:
    n = int(os.path.basename(fpath)[:-4]); t = n / fps
    canvas = Image.new("RGB", (W, H), (18, 18, 22))
    canvas.paste(Image.open(fpath).convert("RGB").resize((853, 640)), (0, 80))
    for k, (tag, label) in enumerate((("duckcam", "Duckiebot 카메라 (주행 입력)"), ("cell", "적재 구역 카메라"))):
        p = os.path.join(cap, f"video_{tag}", os.path.basename(fpath))
        if os.path.exists(p):
            canvas.paste(Image.open(p).convert("RGB").resize((420, 315)), (858, 80 + k * 325))
        ImageDraw.Draw(canvas).text((866, 86 + k * 325), label, font=f_small, fill="white", stroke_width=2, stroke_fill="black")
    d = ImageDraw.Draw(canvas)
    st, led = at(states, t, "WAIT_READY") or "WAIT_READY", at(leds, t, "off")
    d.text((16, 10), "Duckiebot × SO-101 통합 미션 — Isaac Sim 4.5 + ROS 2 Humble", font=f_mid, fill="white")
    d.text((16, 44), f"t = {t:5.1f} s   재생 1.0× (시뮬레이션 시간), 무편집", font=f_small, fill=(190, 190, 190))
    d.text((560, 36), KO.get(st, st), font=f_big, fill="white")
    d.ellipse((1180, 18, 1222, 60), fill=LED_RGB.get(led, (70, 70, 70)), outline="white", width=2)
    d.text((1110, 28), "LED", font=f_mid, fill="white")
    out.append_data(np.asarray(canvas))
out.close()
print("wrote", os.path.join(cap, f"{trial}_demo.mp4"), len(frames), "frames", f"{len(frames) / fps:.1f} s")
