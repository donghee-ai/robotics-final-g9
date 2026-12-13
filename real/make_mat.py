"""R5 실물 셋업 인쇄물: A4 큐브 배치 매트(가로) 1쪽 -> 큐브배치매트_A4.pdf
좌표: 원점 = 로봇 베이스 정렬선 중심, x = 로봇 시점 오른쪽(+), y = 로봇 앞쪽(+), 단위 mm.
실습실에서 준비 자세의 손목 카메라 시야를 확인한 뒤 TRAIN/NEW/BOX 값을 고쳐 다시 실행하십시오.
usage: python make_mat.py
"""
import os

from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas

CUBE = 25  # 큐브 한 변 (mm)
TRAIN = {"①": (15, 140), "②": (62.5, 140), "③": (110, 140),   # 학습 위치 (녹화), 간격 47.5 x 60 mm
         "④": (15, 80), "⑤": (62.5, 80), "⑥": (110, 80)}
NEW = {"ⓐ": (38.75, 110), "ⓑ": (86.25, 110)}                    # 새 위치 (평가 전용, 녹화 금지)
BOX = (-125, 50, -35, 140)                                       # 상자 자리 x0, y0, x1, y1
ORIGIN = (148.5, 24)                                             # 정렬선 중심의 종이 위치 (mm)
MARGIN = 15                                                      # 프린터 비인쇄 영역 + 여유 (mm)

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "큐브배치매트_A4.pdf")
pdfmetrics.registerFont(TTFont("K", "C:/Windows/Fonts/malgun.ttf"))
pdfmetrics.registerFont(TTFont("KB", "C:/Windows/Fonts/malgunbd.ttf"))


def P(x, y):
    """매트 좌표(mm) -> 종이 좌표(pt)"""
    return (ORIGIN[0] + x) * mm, (ORIGIN[1] + y) * mm


def overlaps(a, b):
    return abs(a[0] - b[0]) < CUBE and abs(a[1] - b[1]) < CUBE


def mat(c):
    # 로봇 베이스 정렬선
    c.setStrokeGray(0)
    c.setLineWidth(1.6)
    c.line(*P(-60, 0), *P(60, 0))
    c.setLineWidth(1)
    c.line(*P(0, -4), *P(0, 6))
    c.setFillGray(0)
    c.setFont("KB", 8)
    c.drawCentredString(*P(0, -8), "로봇")

    # 상자 자리
    bx0, by0, bx1, by1 = BOX
    c.setDash(4, 3)
    c.setLineWidth(1)
    c.rect(*P(bx0, by0), (bx1 - bx0) * mm, (by1 - by0) * mm)
    c.setDash()
    c.setFont("KB", 14)
    c.drawCentredString(*P((bx0 + bx1) / 2, (by0 + by1) / 2 - 2), "상자")

    # 학습 위치
    for name, (x, y) in TRAIN.items():
        c.setLineWidth(1.4)
        c.setStrokeGray(0)
        c.rect(*P(x - CUBE / 2, y - CUBE / 2), CUBE * mm, CUBE * mm)
        c.setFont("KB", 16)
        c.drawCentredString(*P(x, y - 3), name)
    # 새 위치
    c.setStrokeColorRGB(0.8, 0.1, 0.1)
    c.setFillColorRGB(0.8, 0.1, 0.1)
    for name, (x, y) in NEW.items():
        c.setDash(2, 2)
        c.setLineWidth(1)
        c.rect(*P(x - CUBE / 2, y - CUBE / 2), CUBE * mm, CUBE * mm)
        c.setDash()
        c.setFont("KB", 13)
        c.drawCentredString(*P(x, y - 2.5), name)
    c.setStrokeGray(0)
    c.setFillGray(0)

    c.showPage()


def main():
    pts = list(TRAIN.values()) + list(NEW.values())
    for i, a in enumerate(pts):
        for b in pts[i + 1:]:
            assert not overlaps(a, b), f"위치가 겹침: {a} {b}"
    W, H = (v / mm for v in landscape(A4))
    xs = [ORIGIN[0] + x + d for x, _ in pts for d in (-CUBE / 2, CUBE / 2)] + [ORIGIN[0] + BOX[0], ORIGIN[0] + BOX[2]]
    ys = [ORIGIN[1] + y + d for _, y in pts for d in (-CUBE / 2, CUBE / 2)] + [ORIGIN[1] + BOX[1], ORIGIN[1] + BOX[3], ORIGIN[1] - 8]
    assert MARGIN <= min(xs) and max(xs) <= W - MARGIN and MARGIN <= min(ys) and max(ys) <= H - MARGIN, "여백 부족"
    c = canvas.Canvas(OUT, pagesize=landscape(A4))
    c.setTitle("SO-101 ACT 큐브 배치 매트 g9")
    mat(c)
    c.save()
    print(OUT)


if __name__ == "__main__":
    main()
