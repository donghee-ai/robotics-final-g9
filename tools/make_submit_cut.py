"""Sim-part cut for the <=1 min submission video (guide 7: edits/speed-ups allowed if shown on screen).
Takes excerpts of the clips made by make_demo_video.py / make_teleop_clip.py / make_clip.py and rewrites the second
header line (y 40-72) of every frame with the segment's real speed, so no frame claims "1.0x, unedited" after a cut.
usage: setup/isaac_python.sh tools/make_submit_cut.py [out.mp4]
"""
import os, sys
import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
C = lambda *p: os.path.join(root, "captures", *p)
F = "/usr/share/fonts/truetype/nanum/NanumSquareRoundB.ttf"
f_title, f_mid, f_small = ImageFont.truetype(F, 40), ImageFont.truetype(F, 24), ImageFont.truetype(F, 18)
FPS = 10
# (clip, first frame, last frame, step, label(t), header width to overwrite); clips are 10 fps. I-demo has its state text and
# LED right of x 550 on the same line -> overwrite only the left part there
SEGS = [
    (C("I-demo", "I-demo_demo.mp4"), 0, 352, 2, lambda t: f"t = {t:5.1f} s   2배속 (시뮬 시간), 전 구간", 550),
    (C("T-04", "T-04_teleop.mp4"), 0, 75, 1, lambda t: "약 2.5배속 (실제 시간 기준), 구간 발췌: teleop 시작 ~ 적재 명령 거부", 1280),
    (C("A-07", "A-07_clip.mp4"), 85, 136, 1, lambda t: f"t = {t:5.1f} s   1.0× (시뮬 시간), 구간 발췌: 라인 끊김 ~ FAILED", 1280),
    (C("I-05", "I-05_clip.mp4"), 300, 365, 1, lambda t: f"t = {t:5.1f} s   1.0× (시뮬 시간), 구간 발췌: 재시도 실패 ~ STOP", 1280),
]

def card(lines, n):
    im = Image.new("RGB", (1280, 720), (18, 18, 22))
    d = ImageDraw.Draw(im)
    for k, (txt, f) in enumerate(lines):
        d.text((80, 260 + k * 60), txt, font=f, fill="white" if k == 0 else (200, 200, 200))
    return [np.asarray(im)] * n

out_path = sys.argv[1] if len(sys.argv) > 1 else C("submit_sim_cut.mp4")
out = imageio.get_writer(out_path, fps=FPS, codec="libx264", quality=8, macro_block_size=8)
n = 0
for fr in card([("Isaac Sim 시뮬레이션 파트", f_title), ("Part A 라인 추종·도킹 · Part B-1 경로점 적재·원격조작 · 통합 미션", f_mid),
                ("편집: 구간 발췌. 배속은 각 화면 상단에 표시", f_small)], 15):
    out.append_data(fr); n += 1
for path, a, b, step, label, wx in SEGS:
    r = imageio.get_reader(path)
    for i in range(a, b + 1, step):
        try:
            im = Image.fromarray(r.get_data(i))
        except IndexError:
            break
        d = ImageDraw.Draw(im)
        d.rectangle((0, 40, wx, 72), fill=(18, 18, 22))
        d.text((16, 44), label(i / 10.0), font=f_small, fill=(255, 255, 255))
        out.append_data(np.asarray(im)); n += 1
    r.close()
out.close()
print("wrote", out_path, n, "frames", f"{n / FPS:.1f} s")
