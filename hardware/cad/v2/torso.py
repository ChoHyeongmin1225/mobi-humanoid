"""v2 몸통 초안: 통(tub) + 덮개(lid) + 받침판(tray). 서보 다섯과 배터리 · 보드가 안에 들어간다(2026-12-09 사용자 결정 5).

    python -m cad.v2.torso            # 겹침 검사 + 그림(out/v2/cad/torso_*.png) + STL(out/v2/cad/)

참고한 구조(파일은 가져오지 않았다): OP 몸통(아래통 + 윗판 — 서보를 벽에 나사로 잡고 혼만 밖으로 낸다)과 microban 몸통(골반 · 가슴 · 윗덮개).
- 고관절 요 서보 2: 혼을 아래로. 앞면이 통 바닥에 앉고, 혼은 바닥 구멍으로 나온다. 바닥 밑에서 나사 넷.
- 어깨 피치 서보 2: 혼을 옆으로. 앞면이 옆벽 안쪽에 붙고, 혼은 벽 구멍으로 나온다. 벽 밖에서 나사 넷.
- 목 팬 서보 1: 혼을 위로. 앞면이 덮개 밑에 붙고, 혼은 덮개 구멍으로 나온다. 덮개 위에서 나사 넷.
- 받침판(tray): 고관절 요 서보 위에 다리 넷으로 서서 배터리 팩을 받친다.
- 보드 받침판(deck): 배터리 팩 위에 다리 넷으로 서서 보드 묶음(Arduino UNO Q + Luwu 서보 구동 보드)을 받친다. 묶음의 단자 변(서보 단자 셋 ·
  스위치 · 배터리 단자)은 몸통 왼쪽을 보고, 충전 잭은 뒷벽 구멍으로 나온다. 왼쪽 벽 창으로 스위치와 USB-C에 손이 닿는다.
서보 몸체는 모두 축에서 뒤쪽으로 눕힌다(가까운 끝면이 앞). 납땜하는 곳은 없다(2026-12-09 밤 사용자 결정).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from build123d import Axis, Box, Cylinder, Plane, Pos, chamfer

from cad.v2 import hd1910 as sv
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"


def servo_frames(P) -> dict:
    """서보 다섯의 자리(틀). 이름 → Plane."""
    S, T, R = P.servo, P.trunk, P.print
    t = S.body[2]
    near = (1, 0, 0)
    return {
        "l_hip_yaw": sv.frame((0, T.hip_y, R.floor + t / 2), (0, 0, -1), near),
        "r_hip_yaw": sv.frame((0, -T.hip_y, R.floor + t / 2), (0, 0, -1), near),
        "l_shoulder": sv.frame((T.shoulder_x, T.w / 2 - R.wall - t / 2, T.shoulder_z), (0, 1, 0), near),
        "r_shoulder": sv.frame((T.shoulder_x, -(T.w / 2 - R.wall - t / 2), T.shoulder_z), (0, -1, 0), near),
        "neck_pan": sv.frame((0, 0, T.h - R.lid - t / 2), (0, 0, 1), near),
    }


def _outer(P, z0: float, z1: float, shrink: float = 0.0):
    """몸통 겉모양(세로 모서리를 깎은 기둥)의 z0~z1 조각. shrink만큼 안으로 들인다."""
    T, R = P.trunk, P.print
    b = Pos(0, 0, (z0 + z1) / 2) * Box(T.d - 2 * shrink, T.w - 2 * shrink, z1 - z0)
    return chamfer(b.edges().filter_by(Axis.Z), max(R.chamfer - shrink * 0.6, 0.5))


def _mount_cuts(P, fr, depth: float):
    """서보 하나를 벽에 잡는 구멍: 혼이 지나가는 큰 구멍 + 모서리 나사 구멍 넷. 벽을 출력 쪽으로 depth만큼 뚫는다."""
    S, R = P.servo, P.print
    t = S.body[2]
    pl = Plane(origin=tuple(sv.to_world(fr, (0, 0, t / 2 + depth / 2 - 0.5))), x_dir=sv.vec(fr.x_dir), z_dir=sv.vec(fr.z_dir))
    cut = pl.location * Cylinder(R.horn_hole_d / 2, depth + 1.0)
    for p in sv.mount_points(S, 1):
        q = Plane(origin=tuple(sv.to_world(fr, (p[0], p[1], t / 2 + depth / 2 - 0.5))), x_dir=sv.vec(fr.x_dir), z_dir=sv.vec(fr.z_dir))
        cut = cut + q.location * Cylinder(R.screw_hole_d / 2, depth + 1.0)
    return cut


def tub(P):
    """통: 바닥 + 네 벽. 위가 열려 있어 받침 없이 바닥을 아래로 두고 뽑는다."""
    T, R = P.trunk, P.print
    top = T.h - R.lid
    body = _outer(P, 0.0, top) - _outer(P, R.floor, top + 1.0, R.wall)
    F = servo_frames(P)
    for n in ("l_hip_yaw", "r_hip_yaw"):
        body = body - _mount_cuts(P, F[n], R.floor)
    for n in ("l_shoulder", "r_shoulder"):
        body = body - _mount_cuts(P, F[n], R.wall)
    c = stack_box(P)
    C = P.controller
    jy, jz = c["y1"] - C.jack[0], c["z0"] + C.shield_top + C.jack[1]
    jw, jh = C.jack_hole
    body = body - Pos(-T.d / 2 + R.wall / 2, jy, jz) * Box(R.wall + 2.0, jw, jh)                    # 뒷벽: 충전 잭
    x0, x1 = c["x0"] + C.window[0], c["x0"] + C.window[1]
    body = body - Pos((x0 + x1) / 2, T.w / 2 - R.wall / 2, (c["z0"] + c["z1"]) / 2) * Box(x1 - x0, R.wall + 2.0, c["z1"] - c["z0"] - 3.0)   # 왼쪽 벽: 스위치 · USB-C 창
    return body


def lid(P):
    """덮개: 판 + 통 안쪽에 끼는 테. 목 팬 서보가 밑에 매달린다."""
    T, R = P.trunk, P.print
    top = T.h - R.lid
    plate = _outer(P, top, T.h)
    lip = _outer(P, top - 3.0, top, R.wall + R.clearance) - _outer(P, top - 4.0, top + 1.0, R.wall + R.clearance + 1.6)
    return (plate + lip) - _mount_cuts(P, servo_frames(P)["neck_pan"], R.lid)


def stack_box(P) -> dict:
    """보드 묶음(UNO Q + 구동 보드)이 차지하는 상자의 끝 좌표. 단자 변은 왼쪽(+y), 충전 잭이 있는 변은 뒤(−x)."""
    T, R, C = P.trunk, P.print, P.controller
    x0 = -T.d / 2 + R.wall + R.clearance
    y1 = T.w / 2 - R.wall - C.edge_gap
    z0 = T.deck_z + T.deck_t
    return {"x0": x0, "x1": x0 + C.pcb[0], "y0": y1 - C.pcb[1], "y1": y1, "z0": z0, "z1": z0 + C.stack_h}


def _legs(P, x: float, y: float, z0: float, z1: float):
    legs = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = Pos(sx * x, sy * y, (z0 + z1) / 2) * Box(4.0, 6.0, z1 - z0)
            legs = leg if legs is None else legs + leg
    return legs


def tray(P):
    """배터리 받침판: 배터리 팩을 받치는 판 + 바닥까지 내려가는 다리 넷(고관절 요 서보 사이)."""
    T, R, B = P.trunk, P.print, P.battery
    d = T.d - 2 * (R.wall + R.clearance)
    plate = Pos(0, 0, T.tray_z + T.tray_t / 2) * Box(d, B.pack[1] + 2.0, T.tray_t)
    return plate + _legs(P, d / 2 - 2.0, 12.0, R.floor, T.tray_z)


def deck(P):
    """보드 받침판: 보드 묶음을 받치는 판 + 배터리 받침판까지 내려가는 다리 넷(배터리 팩 바깥)."""
    T, R, B = P.trunk, P.print, P.battery
    d = T.d - 2 * (R.wall + R.clearance)
    c = stack_box(P)
    plate = _box_((-d / 2, c["y0"] - 1.0, T.deck_z), (d / 2, c["y1"] + 1.0, T.deck_z + T.deck_t))
    return plate + _legs(P, d / 2 - 2.0, B.pack[1] / 2 + 4.0, T.tray_z + T.tray_t, T.deck_z)


def _box_(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return Pos(*((lo + hi) / 2)) * Box(*(hi - lo))


def contents(P) -> dict:
    """안에 드는 것: 서보 다섯(겉모양), 배터리 팩, 보드 묶음 — 이름 → 솔리드."""
    T, B = P.trunk, P.battery
    out = {n: sv.place(sv.envelope(P.servo), fr) for n, fr in servo_frames(P).items()}
    out["battery"] = Pos(0, 0, T.tray_z + T.tray_t + B.pack[2] / 2) * Box(*B.pack)
    c = stack_box(P)
    out["controller"] = _box_((c["x0"], c["y0"], c["z0"]), (c["x1"], c["y1"], c["z1"]))
    return out


def parts(P) -> dict:
    return {"tub": tub(P), "lid": lid(P), "tray": tray(P), "deck": deck(P)}


def check(P) -> dict:
    """겹침(부피 mm³): 안에 드는 것끼리, 안에 드는 것과 출력 부품. 혼이 지나가는 자리는 뚫려 있어야 하므로 모두 0이어야 한다."""
    pr, co = parts(P), contents(P)
    rows = {}
    names = list(co)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = (co[a] & co[b]).volume if (co[a] & co[b]) is not None else 0.0
            rows[f"{a} × {b}"] = float(v)
        for pn, ps in pr.items():
            inter = co[a] & ps
            rows[f"{a} × {pn}"] = float(inter.volume) if inter is not None else 0.0
    return rows


def figure(P, path: Path):
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    pr, co = parts(P), contents(P)
    blue, orange, green = (0.20, 0.32, 0.62, 1.0), (0.95, 0.60, 0.20, 1.0), (0.25, 0.65, 0.35, 1.0)
    inner = [render.Item(n, s, orange if n == "battery" else green if n == "controller" else blue) for n, s in co.items()]
    shell = [render.Item("tub", pr["tub"], (0.80, 0.83, 0.88, 0.35)), render.Item("lid", pr["lid"], (0.80, 0.83, 0.88, 0.35))]
    tray_i = [render.Item("tray", pr["tray"], (0.70, 0.72, 0.76, 1.0)), render.Item("deck", pr["deck"], (0.70, 0.72, 0.76, 1.0))]
    solid = [render.Item("tub", pr["tub"], (0.80, 0.83, 0.88, 1.0)), render.Item("lid", pr["lid"], (0.72, 0.76, 0.82, 1.0))]
    # 보는 방향 = 물체에서 카메라 쪽(x 앞, y 왼쪽, z 위)
    views = [("겉모양 — 앞 왼쪽 위", solid + inner, (1.0, 0.8, 0.5)), ("안 — 앞 왼쪽 위(통 · 덮개 반투명)", shell + tray_i + inner, (1.0, 0.8, 0.5)),
             ("뒤 왼쪽 위 — 충전 잭 구멍과 스위치 창", solid + inner, (-1.0, 0.8, 0.5)), ("안 — 뒤 왼쪽 위", shell + tray_i + inner, (-1.0, 0.8, 0.5)), ("덮개와 목 서보를 뗀 모습 — 위", [solid[0]] + tray_i + inner[:4] + inner[5:], (0.3, 0.2, 1.0)),
             ("밑 — 고관절 요 혼 구멍", solid + inner, (0.6, 0.5, -1.0))]
    ims = []
    for cap, items, d in views:
        arr, _ = render.render_view(items, d, (0, 0, 1), px=760)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(24))
        ims.append(im)
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 60
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 60))
        x += im.size[0]
    T = P.trunk
    ImageDraw.Draw(out).text((14, 12), f"Mobi v2 몸통 초안 — {T.w:.0f} × {T.d:.0f} × {T.h:.0f} mm, 통 + 덮개. 파랑 = 서보 다섯, 주황 = 배터리 팩, 초록 = 보드 묶음(UNO Q + 구동 보드)",
                             fill=(20, 20, 20), font=font(30))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    P = load()
    rows = check(P)
    bad = {k: v for k, v in rows.items() if v > 1e-3}
    print(f"겹침 검사 {len(rows)}쌍 — 겹친 것 {len(bad)}")
    for k, v in bad.items():
        print(f"  {k}: {v:.1f} mm³")
    pr = parts(P)
    for n, s in pr.items():
        bb = s.bounding_box().size
        print(f"  {n}: {bb.X:.1f} × {bb.Y:.1f} × {bb.Z:.1f} mm, 부피 {s.volume / 1000:.1f} cm³")
    print(figure(P, OUT / "torso_draft.png"))


if __name__ == "__main__":
    main()
