"""v2 다리 초안(왼쪽 — 오른쪽은 거울상): microban 방식의 구조를 HD-1910 치수로 새로 그린 것.

    python -m cad.v2.leg            # 영점 자세 겹침 + 관절을 하나씩 돌려 본 겹침 + 그림(out/v2/cad/leg_draft.png)

관절 순서는 고관절 요 → 롤 → 피치 → 무릎 → 발목 피치 → 발목 롤. 좌표는 몸통 틀(원점 = 몸통 밑면 가운데, x 앞 · y 왼쪽 · z 위).
- 고관절 덩어리(hip_block): 롤 서보와 피치 서보를 세워서 앞뒤로 나란히. 두 축은 한 점 C에서 만난다. 롤 서보는 C 뒤에, 피치 서보는 C에 있다.
- 요크(hip_yoke): 요 서보 혼에 붙는 판 + 롤 서보의 앞뒤 혼을 잡는 팔 둘.
- 허벅지(femur): 피치 서보와 무릎 서보의 양쪽 혼을 잡는 옆판 둘 + 가운데 이음.
- 정강이(tibia): 무릎 서보를 감싸는 틀 + 발목 피치 서보의 양쪽 혼을 잡는 옆판 둘.
- 발목 덩어리(ankle_block): 고관절 덩어리를 뒤집은 것(서보가 축에서 위로).
- 발(foot): 발판 + 발목 롤 서보의 앞뒤 혼을 잡는 귀 둘.
서보 몸체는 '틀'(바닥판 + 낮은 벽)에 아래쪽 나사 구멍으로 잡는다 — 혼과 팔이 지나가는 자리를 비운다. 나사 구멍은 아직 그리지 않았다(초안).
"""
from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from build123d import Box, Cylinder, Plane, Pos, Rot

from cad.v2 import hd1910 as sv
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"
JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
LINKS = ("trunk", "hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")       # 관절 i가 LINKS[i] → LINKS[i + 1]을 잇는다
WANT = {"hip_yaw": (-40, 40), "hip_roll": (-25, 40), "hip_pitch": (-95, 45), "knee": (0, 130), "ankle_pitch": (-50, 35), "ankle_roll": (-35, 35)}   # 바라는 범위(°)
RANGE = WANT


def geom(P) -> SimpleNamespace:
    """다리의 기준 점과 서보 자리에서 나오는 값(왼쪽)."""
    S, T, L, R = P.servo, P.trunk, P.leg, P.print
    w, l, t = S.body
    H = t / 2 + S.horn_t                               # 서보 원점에서 혼 바깥 면까지
    far = l - S.axis_from_end
    C = np.array([L.hip_fwd, T.hip_y, -L.hip_drop])
    K = C + [0, 0, -L.thigh]
    A = K + [0, 0, -L.shank]
    g1 = L.arm_t + 2 * L.gap                           # 피치 서보 몸체와 롤 서보 혼 사이(팔 하나 + 틈)
    off_i = -(w / 2 + g1)                              # 축이 만나는 점에서 롤 서보 앞쪽(따라 도는) 혼 바깥 면까지(x)
    off_r = off_i - H                                  # 롤 서보 원점
    off_d = off_r - H                                  # 롤 서보 뒤쪽(구동) 혼 바깥 면
    return SimpleNamespace(w=w, l=l, t=t, H=H, far=far, near=S.axis_from_end, C=C, K=K, A=A, off_i=off_i, off_r=off_r, off_d=off_d,
                           yaw=np.array([0.0, T.hip_y, R.floor - S.horn_t]), sole=float(A[2] - L.ankle_h))


def servo_frames(P) -> dict:
    """다리 서보 다섯의 자리(왼쪽). 구동 혼: 롤은 뒤(−x), 피치 · 무릎은 바깥(+y)."""
    g = geom(P)
    up, dn = (0, 0, 1), (0, 0, -1)
    return {
        "hip_roll": sv.frame(g.C + [g.off_r, 0, 0], (-1, 0, 0), up),
        "hip_pitch": sv.frame(g.C, (0, 1, 0), up),
        "knee": sv.frame(g.K, (0, 1, 0), up),
        "ankle_pitch": sv.frame(g.A, (0, 1, 0), dn),
        "ankle_roll": sv.frame(g.A + [g.off_r, 0, 0], (-1, 0, 0), dn),
    }


def _box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return Pos(*((lo + hi) / 2)) * Box(*(hi - lo))


def _arm_x(P, x0, x1, c, z_end, lug_up: bool):
    """x에 수직인 팔(판): 축 위의 점 c 둘레는 둥글게(혼을 덮는다), z_end까지 뻗는다."""
    L = P.leg
    r = L.arm_w / 2
    disc = Pos((x0 + x1) / 2, c[1], c[2]) * (Rot(Y=90) * Cylinder(r, x1 - x0))
    z0, z1 = (c[2], z_end) if z_end > c[2] else (z_end, c[2])
    return disc + _box((x0, c[1] - r, z0), (x1, c[1] + r, z1))


def _arm_y(P, y0, y1, a, b):
    """y에 수직인 옆판: 두 축 a · b를 잇는 긴 둥근 판(xz 평면에서)."""
    L = P.leg
    r = L.arm_w / 2
    cyl = Rot(X=90) * Cylinder(r, y1 - y0)
    ym = (y0 + y1) / 2
    out = Pos(a[0], ym, a[2]) * cyl + Pos(b[0], ym, b[2]) * cyl
    d = np.array([b[0] - a[0], b[2] - a[2]])
    n = float(np.linalg.norm(d))
    ang = math.degrees(math.atan2(d[0], -d[1]))        # 아래(−z)에서 +x 쪽으로 잰 각
    bar = Pos(a[0], ym, a[2]) * (Rot(Y=-ang) * _box((-r, -(y1 - y0) / 2, -n), (r, (y1 - y0) / 2, 0)))
    return out + bar


def _cradle(P, c, sign: int, x_lo, x_hi):
    """서보 둘(또는 하나)을 감싸는 틀: 축에서 먼 쪽에 바닥판, 축 쪽으로 cradle_top까지 벽. sign = −1이면 서보가 축 아래로(고관절 · 무릎), +1이면 위로(발목)."""
    L, g = P.leg, geom(P)
    hw = g.t / 2 + L.wall
    z_far = c[2] + sign * (g.far + L.wall)
    z_top = c[2] + sign * L.cradle_top
    lo, hi = (z_far, z_top) if sign < 0 else (z_top, z_far)
    return _box((c[0] + x_lo, c[1] - hw, lo), (c[0] + x_hi, c[1] + hw, hi))


def parts(P) -> dict:
    """출력 부품 여섯(왼쪽 다리, 영점 자세). 서보 몸체가 들어갈 자리는 틀에서 파낸다."""
    S, L, F, R = P.servo, P.leg, P.foot, P.print
    g = geom(P)
    fr = servo_frames(P)
    body = {n: sv.place(sv.envelope(S), f) for n, f in fr.items()}
    pocket = lambda n: sv.place(Pos(0, S.axis_from_end - g.l / 2, 0) * Box(g.w + 2 * R.clearance, g.l + 2 * R.clearance, g.t + 2 * R.clearance), fr[n])
    horn_room = lambda n: sv.place(Cylinder(S.horn_d / 2 + 1.0, 2 * g.H + 2.0), fr[n])
    out = {}
    # 요크: 요 혼에 붙는 판 + 롤 서보의 앞뒤 혼을 잡는 팔
    C = g.C
    zt = float(g.yaw[2])
    xi, xd = C[0] + g.off_i, C[0] + g.off_d
    plate = _box((xd - L.arm_t, C[1] - 12.0, zt - L.yoke_plate), (xi + L.arm_t, C[1] + 12.0, zt))
    out["hip_yoke"] = plate + _arm_x(P, xi, xi + L.arm_t, C, zt, True) + _arm_x(P, xd - L.arm_t, xd, C, zt, True)
    # 고관절 덩어리: 롤 · 피치 서보를 감싸는 틀(서보는 아래로)
    blk = _cradle(P, C, -1, g.off_r - g.t / 2 - L.wall, g.w / 2 + L.wall)
    out["hip_block"] = blk - pocket("hip_roll") - pocket("hip_pitch") - horn_room("hip_roll") - horn_room("hip_pitch")
    # 허벅지: 옆판 둘 + 이음
    yo, yi = C[1] + g.H, C[1] - g.H
    web = _box((C[0] + 3.0, yi - L.arm_t, g.K[2] + 17.5), (C[0] + 6.0, yo + L.arm_t, C[2] - 30.0))
    out["femur"] = _arm_y(P, yo, yo + L.arm_t, C, g.K) + _arm_y(P, yi - L.arm_t, yi, C, g.K) + web
    # 정강이: 무릎 서보 틀 + 발목까지 내려가는 옆판 둘. 옆판은 허벅지 옆판과 같은 층이라 무릎 축 둘레(허벅지 옆판 끝이 도는 자리)를 비우고 그 아래에서 시작한다
    K, A = g.K, g.A
    cr = _cradle(P, K, -1, -(g.w / 2 + L.wall), g.w / 2 + L.wall) - pocket("knee") - horn_room("knee")
    top = np.array([K[0], K[1], K[2] - L.arm_w - L.gap])
    arms = _arm_y(P, yo, yo + L.arm_t, top, A) + _arm_y(P, yi - L.arm_t, yi, top, A)
    zb = K[2] - g.far - L.wall
    tie = _box((K[0] - g.w / 2 - L.wall, yi - L.arm_t, zb), (K[0] + g.w / 2 + L.wall, yo + L.arm_t, zb + L.wall + 4.0)) - pocket("knee")
    out["tibia"] = cr + arms + tie
    # 발목 덩어리: 고관절 덩어리를 뒤집은 것(서보는 위로)
    blk = _cradle(P, A, 1, g.off_r - g.t / 2 - L.wall, g.w / 2 + L.wall)
    out["ankle_block"] = blk - pocket("ankle_roll") - pocket("ankle_pitch") - horn_room("ankle_roll") - horn_room("ankle_pitch")
    # 발: 발판 + 롤 서보의 앞뒤 혼을 잡는 귀
    zs = g.sole
    xi, xd = A[0] + g.off_i, A[0] + g.off_d
    sole = _box((A[0] - F.heel, A[1] - F.wid / 2, zs), (A[0] - F.heel + F.len, A[1] + F.wid / 2, zs + F.plate))
    out["foot"] = sole + _arm_x(P, xi, xi + L.arm_t, A, zs + F.plate, False) + _arm_x(P, xd - L.arm_t, xd, A, zs + F.plate, False)
    return out


def link_solids(P) -> dict:
    """링크 → [(이름, 솔리드, 종류)] — 영점 자세. 종류: print(출력 부품) · servo(서보 겉모양)."""
    S = P.servo
    pr = parts(P)
    fr = servo_frames(P)
    sb = {n: sv.place(sv.envelope(S), f) for n, f in fr.items()}
    return {
        "hip_yaw_link": [("hip_yoke", pr["hip_yoke"], "print")],
        "hip_roll_link": [("hip_block", pr["hip_block"], "print"), ("hip_roll_servo", sb["hip_roll"], "servo"), ("hip_pitch_servo", sb["hip_pitch"], "servo")],
        "thigh": [("femur", pr["femur"], "print")],
        "shin": [("tibia", pr["tibia"], "print"), ("knee_servo", sb["knee"], "servo")],
        "ankle_link": [("ankle_block", pr["ankle_block"], "print"), ("ankle_pitch_servo", sb["ankle_pitch"], "servo"), ("ankle_roll_servo", sb["ankle_roll"], "servo")],
        "foot": [("foot", pr["foot"], "print")],
    }


def joint_frames(P) -> dict:
    """관절 → (축 번호, 축 위의 점)."""
    g = geom(P)
    return {"hip_yaw": (2, g.yaw), "hip_roll": (0, g.C), "hip_pitch": (1, g.C), "knee": (1, g.K), "ankle_pitch": (1, g.A), "ankle_roll": (0, g.A)}


def posed(P, q: dict, base: dict | None = None) -> dict:
    """관절 각 q(°)로 놓은 링크별 솔리드. 정운동학: 몸통에서 차례로 관절 변환을 곱한다."""
    base = base or link_solids(P)
    jf = joint_frames(P)
    loc = Pos(0, 0, 0)
    out = {}
    for j, link in zip(JOINTS, LINKS[1:]):
        ax, p = jf[j]
        ang = float(q.get(j, 0.0))
        rot = Rot(X=ang) if ax == 0 else Rot(Y=ang) if ax == 1 else Rot(Z=ang)
        loc = loc * Pos(*p) * rot * Pos(*(-np.asarray(p)))
        out[link] = [(n, loc * s, k) for n, s, k in base[link]]
    return out


def overlaps(P, q: dict, base: dict | None = None, trunk=None, tol: float = 0.05) -> dict:
    """그 자세에서 서로 다른 링크의 솔리드끼리 겹친 부피(mm³) — tol보다 큰 것만. trunk를 주면 몸통(통)과도 본다."""
    ps = posed(P, q, base)
    items = [(link, n, s) for link, lst in ps.items() for n, s, _ in lst]
    if trunk is not None:
        items.append(("trunk", "tub", trunk))
    out = {}
    for i, (la, na, sa) in enumerate(items):
        ba = sa.bounding_box()
        for lb, nb, sb in items[i + 1:]:
            if la == lb:
                continue
            bb = sb.bounding_box()
            if (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z):
                continue
            inter = sa & sb
            v = float(inter.volume) if inter is not None else 0.0
            if v > tol:
                out[f"{na} × {nb}"] = v
    return out


def sweep(P, steps: int = 6, trunk=None) -> dict:
    """관절을 하나씩 범위 끝까지 돌려 본 겹침. 관절 → {각도: {쌍: 부피}}(겹친 것만)."""
    base = link_solids(P)
    out = {"zero": overlaps(P, {}, base, trunk)}
    for j in JOINTS:
        lo, hi = RANGE[j]
        for a in np.linspace(lo, hi, steps + 1):
            if abs(a) < 1e-9:
                continue
            o = overlaps(P, {j: float(a)}, base, trunk)
            if o:
                out.setdefault(j, {})[round(float(a), 1)] = o
    return out


def limits(P, step: float = 2.5, trunk=None) -> dict:
    """관절마다 0에서 바깥으로 step씩 돌려 처음 겹치기 직전까지의 범위(°) — 다른 관절은 0. 바라는 범위(WANT) 안에서만 본다."""
    base = link_solids(P)
    out = {}
    for j in JOINTS:
        lim = []
        for end in WANT[j]:
            sgn = 1.0 if end > 0 else -1.0
            a, ok = 0.0, 0.0
            while abs(a) < abs(end) - 1e-9:
                a = sgn * min(abs(a) + step, abs(end))
                if overlaps(P, {j: a}, base, trunk):
                    break
                ok = a
            lim.append(ok)
        out[j] = (min(lim), max(lim))
    return out


def both_legs(P, cases=None) -> dict:
    """두 다리 사이의 겹침. 경우 이름 → 겹친 쌍(없으면 빈 것). 오른 다리는 왼 다리의 거울상이고, 각도 부호도 거울로 뒤집는다(x · z축 관절)."""
    from build123d import Plane, mirror
    base = link_solids(P)
    cases = cases or {
        "둘 다 요 안쪽 20°": {"hip_yaw": -20.0}, "둘 다 요 안쪽 40°": {"hip_yaw": -40.0},
        "둘 다 롤 안쪽 15°": {"hip_roll": -15.0}, "둘 다 롤 안쪽 25°": {"hip_roll": -25.0},
        "요 안쪽 20° + 롤 안쪽 15°": {"hip_yaw": -20.0, "hip_roll": -15.0},
        "발목 롤 35° + 롤 안쪽 15°": {"hip_roll": -15.0, "ankle_roll": 15.0},
    }
    out = {}
    for name, q in cases.items():
        left = [(n, s) for lst in posed(P, q, base).values() for n, s, _ in lst]
        right = [(n, mirror(s, Plane.XZ)) for n, s in left]            # 왼쪽 자세를 거울에 비춘 것 = 오른쪽이 같은 만큼 안쪽으로
        hit = {}
        for na, sa in left:
            ba = sa.bounding_box()
            for nb, sb in right:
                bb = sb.bounding_box()
                if ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y or ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z:
                    continue
                inter = sa & sb
                vol = float(inter.volume) if inter is not None else 0.0
                if vol > 0.05:
                    hit[f"왼 {na} × 오른 {nb}"] = vol
        out[name] = hit
    return out


def figure(P, path: Path, q: dict | None = None):
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    from cad.v2 import torso
    col = {"print": (0.80, 0.83, 0.88, 1.0), "servo": (0.20, 0.32, 0.62, 1.0)}
    tint = {"hip_yoke": (0.95, 0.75, 0.35, 1.0), "femur": (0.60, 0.80, 0.60, 1.0), "foot": (0.72, 0.74, 0.78, 1.0)}
    items = []
    for lst in posed(P, q or {}).values():
        for n, s, k in lst:
            items.append(render.Item(n, s, tint.get(n, col[k])))
    tp = torso.parts(P)
    items += [render.Item("tub", tp["tub"], (0.80, 0.83, 0.88, 0.45)), render.Item("lid", tp["lid"], (0.80, 0.83, 0.88, 0.45))]
    items += [render.Item(n, s, col["servo"]) for n, s in torso.contents(P).items() if n.endswith("hip_yaw")]
    ims = []
    for cap, d in (("앞 왼쪽", (1.0, 0.9, 0.35)), ("옆(왼쪽에서)", (0.0, 1.0, 0.0)), ("뒤 왼쪽", (-1.0, 0.9, 0.35)), ("앞", (1.0, 0.0, 0.0))):
        arr, _ = render.render_view(items, d, (0, 0, 1), px=900)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(26))
        ims.append(im)
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 64
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 64))
        x += im.size[0]
    L = P.leg
    ImageDraw.Draw(out).text((14, 12), f"Mobi v2 왼쪽 다리 초안 — 허벅지 {L.thigh:.0f} + 정강이 {L.shank:.0f} mm. 파랑 = 서보, 노랑 = 요크, 초록 = 허벅지",
                             fill=(20, 20, 20), font=font(30))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    from cad.v2 import torso
    P = load()
    g = geom(P)
    print(f"C {g.C}, K {g.K}, A {g.A}, 발바닥 z {g.sole:.1f} — 다리 길이(피치 축~발바닥) {g.C[2] - g.sole:.1f} mm")
    for n, s in parts(P).items():
        bb = s.bounding_box().size
        print(f"  {n:12s} {bb.X:6.1f} × {bb.Y:6.1f} × {bb.Z:6.1f} mm  {s.volume / 1000:5.1f} cm³  PLA 꽉 채우면 {s.volume * 1.24e-3:5.1f} g")
    tub = torso.tub(P)
    print("영점 자세 겹침:", overlaps(P, {}, trunk=tub) or "없음")
    lim = limits(P, trunk=tub)
    print("관절을 하나씩 돌렸을 때 겹치지 않는 범위(°) / 바라는 범위:")
    for j in JOINTS:
        print(f"  {j:12s} {lim[j][0]:+6.1f} ~ {lim[j][1]:+6.1f}   / {WANT[j][0]:+d} ~ {WANT[j][1]:+d}")
    print("두 다리 사이:")
    for name, hit in both_legs(P).items():
        print(f"  {name}: " + (f"{len(hit)}쌍이 닿음(가장 큰 겹침 {max(hit.values()):.0f} mm³ — {max(hit, key=hit.get)})" if hit else "닿지 않음"))
    print(figure(P, OUT / "leg_draft.png"))


if __name__ == "__main__":
    main()
