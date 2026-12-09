"""v2 보고서용 작은 그림 둘: 손(가까이서 네 방향)과 가슴 창 · LED 기판(몸통을 비쳐 보이게).

    python -m cad.v2.figs             # → out/v2/cad/hand.png · chest_led.png
"""
from __future__ import annotations

from pathlib import Path

from build123d import Plane, mirror

from cad.v2 import torso, upper
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"


def _sheet(ims, title: str, path: Path):
    from PIL import Image, ImageDraw
    from cad.scene import font
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 60
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 60 + (H - 60 - im.size[1]) // 2))
        x += im.size[0]
    ImageDraw.Draw(out).text((14, 12), title, fill=(20, 20, 20), font=font(26))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def hand_figure(P, path: Path = OUT / "hand.png"):
    """왼손을 앞 · 앞 바깥 · 옆(바깥) · 뒤에서 — 엄지는 몸 쪽, 손가락 셋, 뒤(손바닥 쪽)는 평평."""
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    pu = upper.parts(P)
    g = upper.geom(P)
    A = P.arm
    lo = (g.E[0] - 20.0, g.E[1] - 22.0, g.E[2] - A.fore - 3.0)
    hi = (g.E[0] + 20.0, g.E[1] + 22.0, g.E[2] + 18.0)
    items = [render.Item("forearm", pu["forearm"], (0.86, 0.88, 0.91, 1.0)), render.Item("uf", pu["upper_arm_front"], (0.55, 0.57, 0.62, 1.0)), render.Item("ub", pu["upper_arm_back"], (0.55, 0.57, 0.62, 1.0))]
    ims = []
    for cap, d in (("앞", (1.0, 0.0, 0.0)), ("앞 바깥", (1.0, 0.9, 0.15)), ("옆(바깥에서)", (0.0, 1.0, 0.0)), ("앞 안쪽", (1.0, -0.9, 0.15)), ("뒤(평평한 손바닥 쪽)", (-1.0, 0.0, 0.0))):
        arr, _ = render.render_view(items, d, (0, 0, 1), px=620, bounds=(lo, hi))
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((10, 8), cap, fill=(30, 30, 30), font=font(20))
        ims.append(im)
    return _sheet(ims, f"Mobi v2 왼손 — 엄지가 따로 있는 벙어리장갑(손가락 셋), 손목 띠. 손 폭 {2 * A.hand[0]:.0f} · 길이 {2 * A.hand[2]:.0f} mm", path)


def chest_figure(P, path: Path = OUT / "chest_led.png"):
    """가슴 창: 밖에서 끼우는 삼각형 조각(민트), 창 뒤의 기판 자리(기둥 · 아래 턱 · 걸쇠), 거기 선 LED 기판(초록)과 케이블 자리(주황). 통은 앞쪽만 잘라서 뒤에서 본다."""
    from PIL import Image, ImageDraw
    from build123d import Pos
    from cad import render
    from cad.scene import font
    tub, plug = torso.tub(P), torso.emblem(P)
    led, zone = torso.led_board(P), torso.led_plug_zone(P)
    lf = torso.led_frame(P)
    T = P.trunk
    zc = lf["zc"]
    front = tub & torso._box_((lf["xr"] - 6.0, -T.w / 2 - 2.0, zc - 26.0), (T.front[0] + 2.0, T.w / 2 + 2.0, zc + 19.0))       # 앞벽 조각
    lo, hi = (lf["xr"] - 6.0, -34.0, zc - 26.0), (T.front[0] + 6.0, 34.0, zc + 19.0)
    grey, mint, green, orange = (0.80, 0.83, 0.88, 1.0), (0.30, 0.95, 0.70, 1.0), (0.15, 0.55, 0.30, 1.0), (0.98, 0.60, 0.10, 0.75)
    whole = [render.Item("tub", tub, grey), render.Item("plug", Pos(9.0, 0, 0) * plug, mint)]
    mount = [render.Item("tub", front, grey), render.Item("plug", plug, mint)]
    with_board = mount + [render.Item("led", led, green), render.Item("zone", zone, orange)]
    side = [render.Item("tub", front & torso._box_((0, -60, 0), (60, 2.0, 200)), grey), render.Item("plug", plug, mint), render.Item("led", led, green)]
    ims = []
    for cap, its, d, bounds in (("앞 — 조각을 밖에서 끼운다", whole, (1.0, 0.45, 0.25), ((-T.back - 2.0, -T.w / 2 - 2.0, zc - 37.0), (T.front[0] + 12.0, T.w / 2 + 2.0, zc + 31.0))),
                                ("뒤에서 — 기판 자리: 기둥 넷 · 아래 턱 · 걸쇠", mount, (-1.0, 0.45, 0.35), (lo, hi)),
                                ("뒤에서 — 기판을 끼운 모습(주황 = 케이블 자리)", with_board, (-1.0, -0.45, 0.35), (lo, hi)),
                                ("옆에서(가운데를 자른 모습)", side, (0.0, 1.0, 0.0), ((lf["xr"] - 6.0, -30.0, zc - 26.0), (T.front[0] + 3.0, 2.0, zc + 19.0)))):
        arr, _ = render.render_view(its, d, (0, 0, 1), px=720, bounds=bounds)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((10, 8), cap, fill=(30, 30, 30), font=font(20))
        ims.append(im)
    return _sheet(ims, "Mobi v2 가슴 창 — 민트 = 삼각형 조각(레진으로 굳히거나 뽑은 것), 초록 = LED 기판(Arduino Modulino Pixels — Qwiic 케이블로 꽂는다, 납땜 없음)", path)


def main():
    P = load()
    print(hand_figure(P))
    print(chest_figure(P))


if __name__ == "__main__":
    main()
