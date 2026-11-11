"""단계 3.5 외장 + 3.6 머리 초안(SPEC v1.9 — 사용자 승인 전) 확인.

    python -m cad.stage35             # 약 1분 반 → docs/reports/stage35_36/*.png, out/reports/stage35_36_draft.json

- 그림: refs 네 장(정면·뒤·왼쪽 옆·위)과 같은 방향으로 나란히(로봇 크기를 맞춤), 3/4 앞을 refs 정면과 나란히(docs/reports/stage35_36/
  draft_iso.png), 같은 것에 DARwIn-OP 사진(refs_private)을 끼운 그림은 out/reports/stage35_36_private/draft_iso_darwin.png에만
  (남의 사진 — 커밋하지 않고 사용자에게만 보낸다), 머리 정면을 가장 작은·1호기·가장 큰 폰으로. 그림의 폰은 1호기 어림(phone.render_outline), 화면의 눈은 앱 몫(그림에만).
  색은 출력물 모두 같은 짙은 회색(exterior.color), 서보 검정, 혼 은색.
- 질량: 덮개·모양 바꾼 부품을 출력 방향 STL로 내보내 PrusaSlicer(cad.slicer_mass와 같은 설정)로 — 외장 70 g 대비. 머리 부품은
  params print_mass_g(같은 방법) + 링 모듈 어림 — 머리 부품 40 g 대비.
- 겹침: 덮개·머리(가장 큰 폰)·모양 바꾼 부품을 넣은 모델에서 관절 하나씩 0°에서 범위 끝 + 정지턱 5°까지 1° 간격(sweep.contexts 포함),
  mj_geomDistance로 잰 가장 가까운 틈. 같은 팔·다리 사슬과 몸통·머리는 범위 안 겹침 0·정지턱 자세까지 1.0 이상(stop_check.servo_gap_min),
  다른 팔·다리와 닿는 것은 단계 2처럼 감시 몫으로 따로. 같은 몸체 부품끼리는 영점 자세 정적 틈을 본다(MuJoCo는 같은 몸체를 보지 않는다).
- 보행 중 손–다리 최소 거리: 1호기 R3 걸음새(10.2 V 이름값)를 돌려 얻은 자세를 손을 키우고 덮개를 넣은 모델에 다시 놓아 잰다.
"""
from __future__ import annotations

import json
import math
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from cad import ROOT, refs, render
from cad.assemblies import robot as rb
from cad.params import load
from cad.parts import covers as cv
from cad.parts import head as hd
from cad.parts.prim import Part, Prim

FIG = ROOT / "docs" / "reports" / "stage35_36"
OUT = ROOT / "out" / "reports" / "stage35_36_draft.json"
DARWIN = ROOT / "refs_private" / "darwin_op.jpg"
PRIVATE = ROOT / "out" / "reports" / "stage35_36_private"   # DARwIn-OP 사진이 든 그림(커밋 안 함)
# 그림 색(그림 설정 — 치수 아님). 출력물은 한 색(exterior.color = 짙은 회색), 서보 검정
CHARCOAL = (0.26, 0.265, 0.28, 1.0)
COLOR = {"servo": (0.07, 0.07, 0.08, 1.0), "horn": (0.62, 0.63, 0.66, 1.0), "phone": (0.05, 0.05, 0.06, 1.0),
         "screen": (0.01, 0.01, 0.015, 1.0), "eye": (0.45, 0.92, 0.70, 1.0), "pad": (0.12, 0.12, 0.12, 1.0),
         "magnet": (0.55, 0.56, 0.6, 1.0)}
VIEWS = {   # 보는 방향(물체 → 카메라), 화면 위 — refs 그림과 같게(왼쪽 옆 = 앞이 왼쪽, 위 그림 = 앞이 아래)
    "front": ((1, 0, 0), (0, 0, 1)), "back": ((-1, 0, 0), (0, 0, 1)),
    "side": ((0, 1, 0), (0, 0, 1)), "top": ((0, 0, 1), (-1, 0, 0)),
}
ISO_FRONT = ((1.0, -0.62, 0.32), (0, 0, 1))    # 3/4 앞(로봇 오른쪽 앞에서, 사진과 비슷하게)
REF = {"front": "refs/front.png", "back": "refs/back.png", "side": "refs/left_side.png", "top": "refs/top.png"}
TITLE = {"front": "정면", "back": "뒤", "side": "왼쪽 옆", "top": "위(앞이 아래)"}
PX_PER_MM = 2.4
ISO_PX = 1100
HEAD_PX_PER_MM = 3.0
EYE_R, EYE_IN, EYE_DY = 0.17, 0.62, 0.17   # 그림 눈: 폰 폭 비율 반지름, 안쪽 비율, 폰 길이 비율 좌우 자리
PAD = 0.03            # 자른 그림 둘레 여백(그림 큰 변 비율)
GAP_PX = 40           # 나란히 놓은 두 그림 사이
NEAR_X = 2.0          # 틈 규칙의 이 배수 안으로 들어온 쌍만 적는다
AXIS_TOL_DEG = 5.0    # 접촉 방향이 도는 관절 축과 이 각도 안이면 '축 방향 틈'(나란히 미끄러지는 면)
WALK_SCENS = ("fwd_10", "side_40", "side_60", "turn_12")    # 손–다리 거리를 볼 1호기 걸음새
WALK_EVERY = 2        # 정책 주기 자세 가운데 몇 개마다 하나씩 잴지
HAND_LEG_REACH_MM = 40.0
WORSE_TOL_MM = 0.1    # 본 모델보다 이만큼 넘게 가까워지면 '나빠짐'


def _log(t0, msg):
    print(f"[{time.time() - t0:6.1f}s] {msg}", flush=True)


def _mirror(p: Part) -> Part:
    name = "r_" + p.name[2:] if p.name.startswith("l_") else "r_" + p.name
    link = "r_" + p.link[2:] if p.link.startswith("l_") else p.link
    return p.mirror(name, link)


def build(P):
    """(조립, 설계 부품 전체(덮개·모양 바꿈·가장 큰 폰), 덮개, 바꾼 부품 이름 → (전, 후))."""
    A = rb.assembly(P)
    F = A["frames"]
    parts = A["parts"]
    cov = []
    for p in cv.parts(P, F, parts):
        cov += [p, _mirror(p)]
    new = cv.restyle(P, F, parts)
    for n in ("l_forearm", "l_foot"):
        new["r_" + n[2:]] = _mirror(new[n])
    changed = {n: (next(p for p in parts if p.name == n), q) for n, q in new.items()}
    allp = [new.get(p.name, p) for p in parts] + cov
    return A, allp, cov, changed


def _shifted(p: Part, dz: float) -> Part:
    from build123d import Pos
    src = p
    return Part(p.name, p.link, [Prim(pr.kind, (pr.center[0], pr.center[1], pr.center[2] + dz), pr.size, pr.axis) for pr in p.add],
                p.cut, p.kind, p.printed, p.print_up, p.collide, p.mass, lambda: Pos(0, 0, dz) * src.solid, p.note)


def scene_parts(P, A, allp, which: str = "case", eyes: bool = True):
    """그림용 부품: 폰을 which 크기로 바꾸고 아래 받침을 그 폰 자리로 올린다. 화면·눈(앱 그림 자리, eyes)을 더한다."""
    from build123d import Box, Cylinder, Pos, Rot
    F, M = A["frames"], A["mounts"]
    L = hd.layout(P, F, M)
    dz = hd.rest_shift(P, which)
    out = []
    for p in allp:
        if p.name == "phone":
            out.append(hd.phone_part(P, F, L, which))
        elif p.name in ("head_rest", "head_rest_pads"):
            out.append(_shifted(p, dz))
        else:
            out.append(p)
    l_, w_, t_ = hd.phone_mod.size(P, which)
    b = P.phone.screen_border
    x_f = L["x_pb"] + t_
    zc = L["z_pad"] + dz + w_ / 2
    eps = P.stop_fillet.eps
    screen = Pos(x_f + eps, 0.0, zc) * Box(eps, l_ - 2 * b, w_ - 2 * b)
    dot = [Prim.box((x_f, -1, zc - 1), (x_f + eps, 1, zc + 1))]
    extra = [Part("screen", "head", dot, kind="screen", printed=False, collide=False, mass=0.0, solid_fn=lambda: screen)]
    for i, sy in enumerate((-1, 1) if eyes else ()):
        c = Pos(x_f + 2 * eps, sy * l_ * EYE_DY, zc) * Rot(0, 90, 0)
        ring = c * Cylinder(w_ * EYE_R, eps) - c * Cylinder(w_ * EYE_R * EYE_IN, 2 * eps)
        extra.append(Part(f"eye_{i}", "head", dot, kind="eye", printed=False, collide=False, mass=0.0,
                          solid_fn=lambda ring=ring: ring))
    return out + extra


# ------------------------------------------------------------------ 그림
def _items(parts):
    out = []
    for p in parts:
        if p.kind in ("keepout", "battery", "pcb") or p.solid is None:
            continue                                      # 몸통 속(그림에서 안 보임)
        rgba = COLOR.get(p.kind, CHARCOAL if p.printed or p.kind == "cover" else COLOR["pad"])
        out.append(render.Item(p.name, p.solid, rgba))
    return out


def renders(parts):
    items = _items(parts)
    out = {}
    for v, (d, up) in VIEWS.items():
        out[v], _ = render.render_view(items, d, up, ppm=PX_PER_MM, margin=PAD)
    d, up = ISO_FRONT
    out["iso"], _ = render.render_view(items, d, up, px=ISO_PX, margin=PAD)
    return out


def head_fronts(P, A, allp):
    """머리 정면(가장 작은·1호기·가장 큰 폰). 받침판·뒤 덮개가 폰 뒤에 숨는지."""
    F = A["frames"]
    X = hd.extent(P, F, A["mounts"], "max")
    half = P.phone.envelope_max[0] / 2 + P.head.rest_pads.width
    lo, hi = (-half, -half, F["z_top"]), (half, half, X["top"] + P.head.rest_pads.width)
    out = {}
    for which in ("min", "case", "max"):
        ps = [p for p in scene_parts(P, A, allp, which) if p.link in ("head", "neck") or p.name == "torso_top"]
        out[which], _ = render.render_view(_items(ps), (1, 0, 0), (0, 0, 1), ppm=HEAD_PX_PER_MM, bounds=(lo, hi), margin=PAD)
    return out


def hidden_check(P, A) -> dict:
    """정면에서 가장 작은 폰(링 가운데 맞춤) 뒤에 숨는지: 받침판·뒤 덮개 바깥 끝 ~ 폰 외곽(mm, 양수 = 숨음)."""
    F, M = A["frames"], A["mounts"]
    L = hd.layout(P, F, M)
    l_, w_, _ = hd.phone_mod.size(P, "min")
    z0 = L["z_pad"] + hd.rest_shift(P, "min")
    zr = L["z_ring"]
    c = L["cover"]
    return {"plate_top": (z0 + w_) - (zr + P.head_parts.plate_d / 2), "plate_bottom": (zr - P.head_parts.plate_d / 2) - z0,
            "cover_top": (z0 + w_) - (zr + c["half_h"]), "cover_bottom": (zr - c["half_h"]) - z0,
            "cover_side": l_ / 2 - c["half_w"], "phone_min": [l_, w_], "ring_center_above_phone_center": zr - (z0 + w_ / 2)}


def _box(mask):
    rows, cols = np.where(mask.any(axis=1))[0], np.where(mask.any(axis=0))[0]
    return rows.min(), rows.max(), cols.min(), cols.max()


def ref_robot(view):
    rgb = np.asarray(Image.open(ROOT / REF[view]).convert("RGB"))
    m, top, bot = refs.robot_mask(rgb)
    keep = np.zeros_like(m)
    for k in range(top, bot + 1):
        for a, b in refs._runs(m[k]):
            keep[k, a:b + 1] = True
    return rgb, _box(keep)


def _crop_model(img):
    mm = img.astype(float).mean(axis=2) < 250
    q0, q1, p0, p1 = _box(mm)
    pad = int(PAD * max(q1 - q0, p1 - p0))
    return img[max(q0 - pad, 0):q1 + pad, max(p0 - pad, 0):p1 + pad], (q1 - q0, p1 - p0)


def pair(view, model):
    rgb, (r0, r1, c0, c1) = ref_robot(view)
    mod, (mh, mw) = _crop_model(model)
    s = mw / (c1 - c0) if view == "top" else mh / (r1 - r0)
    pad = int(PAD * max(r1 - r0, c1 - c0))
    ref = Image.fromarray(rgb[max(r0 - pad, 0):r1 + pad, max(c0 - pad, 0):c1 + pad])
    ref = ref.resize((max(int(ref.width * s), 1), max(int(ref.height * s), 1)), Image.LANCZOS)
    mod = Image.fromarray(mod)
    H = max(ref.height, mod.height)
    out = Image.new("RGB", (ref.width + GAP_PX + mod.width, H), (255, 255, 255))
    out.paste(ref, (0, (H - ref.height) // 2))
    out.paste(mod, (ref.width + GAP_PX, (H - mod.height) // 2))
    return np.asarray(out), [0, ref.width + GAP_PX]


def _font(size):
    from PIL import ImageFont
    from matplotlib import font_manager
    fs = [f for f in font_manager.fontManager.ttflist if f.name == "Noto Sans CJK KR" and f.weight == 400]
    return ImageFont.truetype(fs[0].fname, size, index=1) if fs else ImageFont.load_default()


def _labelled(im, xs, labels, font):
    from PIL import ImageDraw
    head = int(font.size * 1.8)
    out = Image.new("RGB", (im.shape[1], im.shape[0] + head), (255, 255, 255))
    out.paste(Image.fromarray(im), (0, head))
    dr = ImageDraw.Draw(out)
    for x, lab in zip(xs, labels):
        dr.text((x, 0), lab, fill=(30, 30, 30), font=font)
    return out


def _row(images, height):
    """그림 여러 장을 같은 높이로 나란히(그림, 각 시작 x)."""
    ims = [Image.fromarray(i) if isinstance(i, np.ndarray) else i for i in images]
    ims = [i.resize((max(int(i.width * height / i.height), 1), height), Image.LANCZOS) for i in ims]
    W = sum(i.width for i in ims) + GAP_PX * (len(ims) - 1)
    out = Image.new("RGB", (W, height), (255, 255, 255))
    xs, x = [], 0
    for i in ims:
        out.paste(i, (x, 0))
        xs.append(x)
        x += i.width + GAP_PX
    return np.asarray(out), xs


def _stack(rows, title, font, path):
    from PIL import ImageDraw
    sep = GAP_PX * 2
    title_h = int(font.size * 2.2)
    W = max(r.width for r in rows)
    H = title_h + sum(r.height for r in rows) + sep * (len(rows) - 1)
    fig = Image.new("RGB", (W, H), (255, 255, 255))
    ImageDraw.Draw(fig).text((0, 0), title, fill=(0, 0, 0), font=font)
    y = title_h
    for r in rows:
        fig.paste(r, (0, y))
        y += r.height + sep
    fig.save(path, optimize=True)


def _side_by_side(a, b):
    out = Image.new("RGB", (a.width + GAP_PX * 2 + b.width, max(a.height, b.height)), "white")
    out.paste(a, (0, 0))
    out.paste(b, (a.width + GAP_PX * 2, (out.height - b.height) // 2))
    return out


def figures(imgs, heads, hidden, path_dir):
    font = _font(30)
    lab = {}
    for v in VIEWS:
        im, xs = pair(v, imgs[v])
        lab[v] = _labelled(im, xs, [f"refs — {TITLE[v]}", f"초안 — {TITLE[v]}"], font)
        lab[v].save(path_dir / f"draft_{v}.png", optimize=True)
    _stack([_side_by_side(lab["front"], lab["back"]), _side_by_side(lab["side"], lab["top"])],
           "단계 3.5·3.6 초안(확인용) — refs와 같은 방향, 로봇 크기를 맞춰 나란히. 출력물은 모두 짙은 회색 한 색, 서보 검정, 혼 은색. "
           "폰은 1호기 어림 167 × 82 × 13, 화면의 눈은 앱 그림 자리", font, path_dir / "draft_compare.png")
    iso, _ = _crop_model(imgs["iso"])
    rgb, (r0, r1, c0, c1) = ref_robot("front")
    ref = rgb[r0:r1, c0:c1]
    im, xs = _row([iso, ref], iso.shape[0])
    _labelled(im, xs, ["초안 — 3/4 앞", "refs — 정면"], font).save(path_dir / "draft_iso.png", optimize=True)
    if DARWIN.exists():     # 남의 사진이 든 그림은 커밋하지 않는 out/에만(SPEC v1.9 — 사용자에게만 따로 보낸다)
        PRIVATE.mkdir(parents=True, exist_ok=True)
        im, xs = _row([iso, np.asarray(Image.open(DARWIN).convert("RGB")), ref], iso.shape[0])
        _labelled(im, xs, ["초안 — 3/4 앞", "DARwIn-OP 사진(느낌만 참고, 저장소 밖)", "refs — 정면"],
                  font).save(PRIVATE / "draft_iso_darwin.png", optimize=True)
    names = {"min": "가장 작은 폰 145 × 65 × 8", "case": "1호기 어림 167 × 82 × 13", "max": "가장 큰 폰 175 × 85 × 16"}
    crops = [_crop_model(heads[k])[0] for k in ("min", "case", "max")]
    im, xs = _row(crops, max(c.shape[0] for c in crops))
    _stack([_labelled(im, xs, [names[k] for k in ("min", "case", "max")], font)],
           f"머리 정면 — 받침판·뒤 덮개가 가장 작은 폰 뒤에 숨는지(뒤 덮개 위·아래·옆 여유 {hidden['cover_top']:.1f} · "
           f"{hidden['cover_bottom']:.1f} · {hidden['cover_side']:.1f} mm)", font, path_dir / "head_phones.png")


# ------------------------------------------------------------------ 질량
def slicer_masses(P, parts) -> dict:
    """출력 방향 STL → PrusaSlicer(g)."""
    from cad import checks2 as ck
    from cad.slicer_mass import slice_one
    out = {}
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        for p in parts:
            if not p.printed or p.name.startswith("r_"):
                continue
            s = ck.on_bed(p.solid, p.print_up)
            V, F = render.tessellate(s, P.stage2_checks.mesh_tol, P.stage2_checks.mesh_ang)
            stl = td / f"{p.name}.stl"
            render.write_stl(stl, V, F)
            out[p.name] = slice_one(P, stl, td)["g"]
    return out


def mass_table(P, A, cov, changed) -> dict:
    pm = dict(P.print_mass_g)
    sl = slicer_masses(P, list(cov) + [q for _, q in changed.values()])
    covers = {p.name: sl[p.name] for p in cov if p.name in sl}
    restyle = {}
    for n, (a, b) in changed.items():
        if n.startswith("r_"):
            continue
        k = 2 if n.startswith("l_") else 1
        restyle[n] = {"before": pm[n], "after": sl[n], "count": k, "dg": k * (sl[n] - pm[n])}
    cov_g = 2 * sum(covers.values())                       # 왼쪽(어깨 캡은 가운데 부품의 왼쪽) — 오른쪽은 거울 짝
    ext = cov_g + sum(r["dg"] for r in restyle.values())
    head = {n: pm[n] for n in ("head_tilt_bracket", "head_mount", "head_rest", "head_rear_cover")}
    bought = {"magsafe_ring": P.head_parts.ring.mass}
    return {"covers": covers, "covers_g": cov_g, "restyle": restyle, "exterior_g": ext, "exterior_max": P.exterior.mass_max,
            "head_prints": head, "head_bought": bought, "head_parts_g": sum(head.values()) + sum(bought.values()),
            "head_budget": P.mass_budget_g.head - P.phone.mass_max}


# ------------------------------------------------------------------ 겹침
def _model(P, A, parts):
    from sim.scripts import gen_mjcf2 as g2
    ms = {p.name: A["masses"].get(p.name, 0.0) for p in parts}
    return mujoco.MjModel.from_xml_string(g2.to_xml(P, A["links"], parts, ms, name="stage35_36"))


def sweep(P, A, allp, subjects: set):
    """subjects(부품 이름) 형상과 다른 몸체 형상 사이 가장 가까운 틈(관절 하나씩 훑기)."""
    from sim.scripts import gen_mjcf2 as g2, sweep2
    gap = P.stop_check.servo_gap_min
    m = _model(P, A, allp)
    d = mujoco.MjData(m)
    names = [m.geom(i).name for i in range(m.ngeom)]
    body = m.geom_bodyid
    solid = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
    sub = np.array([i for i in range(m.ngeom) if solid[i] and names[i].split("__")[0] in subjects])
    oth = np.array([i for i in range(m.ngeom) if solid[i]])
    reach = NEAR_X * gap * g2.MM
    ft = np.zeros(6)

    def near(axis):
        x, rb_ = d.geom_xpos, m.geom_rbound
        dd = np.linalg.norm(x[sub][:, None, :] - x[oth][None, :, :], axis=2) - rb_[sub][:, None] - rb_[oth][None, :]
        out = {}
        for a, b in zip(*np.where(dd < reach)):
            ga, gb = int(sub[a]), int(oth[b])
            if body[ga] == body[gb]:
                continue
            dist = mujoco.mj_geomDistance(m, d, ga, gb, reach, ft)
            if dist >= reach:
                continue
            (b1, g1), (b2, g2_) = sorted(((m.body(body[ga]).name, names[ga].split("__")[0]),
                                          (m.body(body[gb]).name, names[gb].split("__")[0])))
            v = ft[3:] - ft[:3]
            nv = float(np.linalg.norm(v))
            along = axis is not None and nv > 0 and abs(float(np.dot(v / nv, axis))) > math.cos(math.radians(AXIS_TOL_DEG))
            key = (b1, b2, g1, g2_)
            mm = dist / g2.MM
            if mm < out.get(key, (math.inf, False))[0]:
                out[key] = (mm, along)
        return out

    sweep2.set_pose(m, d, {})
    zero = {k: v[0] for k, v in near(None).items()}
    margin = P.stage2_checks.stop_margin
    jobs = [(m.joint(i).name, {}) for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    jobs += [(j, dict(base)) for j, base in P.sweep.contexts.items()]
    worst = {}
    for name, base in jobs:
        jid = m.joint(name).id
        lo, hi = np.degrees(m.jnt_range[jid])
        b0 = base.get(name, 0.0)
        for sign, end in ((1, hi), (-1, lo)):
            stop = end + sign * margin
            for k in range(int(math.ceil(abs(stop - b0))) + 1):
                a = b0 + sign * min(k, abs(stop - b0))
                sweep2.set_pose(m, d, {**base, name: a})
                axis = d.xaxis[jid].copy()
                inside = sign * (end - a) >= 0
                for key, (dist, along) in near(axis).items():
                    w = worst.setdefault(key, {"in": (math.inf, None, False), "past": (math.inf, None, False)})
                    slot = "in" if inside else "past"
                    if dist < w[slot][0]:
                        w[slot] = (dist, [name, round(a, 1), base], along)
    rows = []
    for key, w in sorted(worst.items()):
        cls = sweep2.classify((key[0], key[1]))
        mi, mp = w["in"][0], w["past"][0]
        low = min(mi, mp)
        rec = {"links": list(key[:2]), "parts": list(key[2:]), "class": cls, "zero_mm": zero.get(key),
               "min_in_range_mm": None if mi == math.inf else mi, "at": w["in"][1], "along_axis": w["in"][2],
               "min_past_end_mm": None if mp == math.inf else mp, "past_at": w["past"][1]}
        rec["ok"] = cls not in ("same", "torso") or low >= gap - P.stop_fillet.eps
        rows.append(rec)
    return {"rows": rows, "n_fail": sum(not r["ok"] for r in rows),
            "n_other_limb": sum(r["class"] not in ("same", "torso") for r in rows), "gap_rule_mm": gap}


def compare(sw, base, covers: set, changed: set) -> dict:
    """덮개가 낀 쌍(규칙대로), 모양 바꾼 부품 쌍은 본 모델보다 나빠진 것만, 머리 쌍은 모두."""
    key = lambda r: (tuple(r["links"]), tuple(r["parts"]))             # noqa: E731
    b = {key(r): r for r in base["rows"]}

    def low(r):
        v = [x for x in (r["min_in_range_mm"], r["min_past_end_mm"]) if x is not None]
        return min(v) if v else math.inf
    cov_rows, worse, head = [], [], []
    for r in sw["rows"]:
        ps = set(r["parts"])
        if ps & covers:
            cov_rows.append(r)
        elif "head" in r["links"]:
            r0 = b.get(key(r))
            head.append(dict(r, before=None if r0 is None else low(r0)))
        elif ps & changed:
            r0 = b.get(key(r))
            if r0 is None or low(r) < low(r0) - WORSE_TOL_MM:
                worse.append(dict(r, before=None if r0 is None else low(r0)))
    return {"covers": cov_rows, "n_cover_fail": sum(not r["ok"] for r in cov_rows), "worse": worse,
            "n_worse": len(worse), "head": head}


def static_overlaps(P, A, allp, subjects: set) -> list:
    """같은 몸체(링크) 안 다른 부품과의 영점 자세 틈(mm) — 음수면 겹침."""
    m = _model(P, A, allp)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    part = [m.geom(i).name.split("__")[0] for i in range(m.ngeom)]
    ft = np.zeros(6)
    out = {}
    reach = P.stop_check.servo_gap_min * NEAR_X / 1000
    for i in range(m.ngeom):
        if part[i] not in subjects or m.geom_contype[i] == 0:
            continue
        for j in range(m.ngeom):
            if m.geom_bodyid[j] != m.geom_bodyid[i] or part[j] == part[i] or m.geom_contype[j] == 0:
                continue
            dist = mujoco.mj_geomDistance(m, d, i, j, reach, ft)
            if dist < reach:
                key = tuple(sorted((part[i], part[j])))
                out[key] = min(out.get(key, math.inf), dist * 1000)
    return [{"parts": list(k), "gap_mm": v} for k, v in sorted(out.items(), key=lambda kv: kv[1])]


def _walk_poses(args):
    """1호기 걸음새 하나를 돌려 정책 주기 관절각(deg)을 모은다."""
    scen, every = args
    from sim.stage3 import gate31 as g31, gate32 as g32
    from sim.stage3.gate33 import BEST
    P = load()
    if BEST not in g32.BEST_FILES:
        g32.BEST_FILES.append(BEST)
    gaits, _ = g32.gaits_for(P, "R3")
    g = gaits.get(scen) or gaits.get(g32.base_scen(scen)) or gaits.get("fwd_10")
    r, tr = g31.walk31(P, "R3", g32.base_scen(scen), g["gp"], volts=float(P.actuation.judge_voltage), dist_every=0,
                       keep_trace=True)
    if tr is None:
        return scen, False, []
    sim = tr[0]
    J = sim.joints
    adr = [sim.m.jnt_qposadr[sim.m.joint(j).id] for j in J]
    poses = [{j: math.degrees(q[a]) for j, a in zip(J, adr)} for _, q in sim.log_pose[::every]]
    return scen, bool(r.get("ok")), poses


def hand_leg(P, A, allp, base_parts, jobs=4) -> dict:
    """보행 중 손(아래팔 몸체) ~ 다리 몸체(덮개 포함) 최소 거리 — 키운 손·덮개 모델과 원래 모델."""
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_walk_poses, [(s, WALK_EVERY) for s in WALK_SCENS]))
    legs = ("hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")
    out = {}
    for label, parts in (("draft", allp), ("before", base_parts)):
        m = _model(P, A, parts)
        d = mujoco.MjData(m)
        solid = m.geom_contype != 0
        bn = [m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)]
        hand = np.array([i for i in range(m.ngeom) if solid[i] and bn[i].endswith("forearm")])
        leg = np.array([i for i in range(m.ngeom) if solid[i] and any(bn[i].endswith(x) for x in legs)])
        ft = np.zeros(6)
        reach = HAND_LEG_REACH_MM / 1000
        rows = {}
        for scen, ok, poses in res:
            best = (math.inf, None)
            for k, ang in enumerate(poses):
                d.qpos[:] = m.qpos0
                for j, a in ang.items():
                    d.qpos[m.jnt_qposadr[m.joint(j).id]] = math.radians(a)
                mujoco.mj_kinematics(m, d)
                x, rb_ = d.geom_xpos, m.geom_rbound
                dd = np.linalg.norm(x[hand][:, None, :] - x[leg][None, :, :], axis=2) - rb_[hand][:, None] - rb_[leg][None, :]
                for a, b in zip(*np.where(dd < reach)):
                    dist = mujoco.mj_geomDistance(m, d, int(hand[a]), int(leg[b]), reach, ft)
                    if dist < best[0]:
                        best = (dist, [_pname(m, int(hand[a])), _pname(m, int(leg[b])), k])
            rows[scen] = {"ok": ok, "n_poses": len(poses), "min_mm": None if best[0] == math.inf else best[0] * 1000,
                          "pair": best[1]}
        out[label] = rows
    return out


def _pname(m, g):
    return m.geom(g).name.split("__")[0]


def main():
    t0 = time.time()
    P = load()
    A, allp, cov, changed = build(P)
    _log(t0, f"부품 {len(allp)}개(덮개 {len(cov)}, 모양 바꿈 {len(changed)})")
    FIG.mkdir(parents=True, exist_ok=True)
    imgs = renders(scene_parts(P, A, allp, "case"))
    heads = head_fronts(P, A, allp)
    hid = hidden_check(P, A)
    figures(imgs, heads, hid, FIG)
    _log(t0, "그림")
    ms = mass_table(P, A, cov, changed)
    _log(t0, f"질량: 외장 {ms['exterior_g']:.1f} g(상한 {ms['exterior_max']}), 머리 부품 {ms['head_parts_g']:.1f} g(예산 {ms['head_budget']})")
    subjects = {p.name for p in cov} | set(changed) | {p.name for p in allp if p.link == "head"}
    sw = sweep(P, A, allp, subjects)
    base = sweep(P, A, A["parts"], subjects)                # 덮개·모양 바꿈 없는 본 모델(새 머리는 같다)
    sw["compare"] = compare(sw, base, {p.name for p in cov}, set(changed))
    _log(t0, f"훑기: 쌍 {len(sw['rows'])}, 덮개 문제 {sw['compare']['n_cover_fail']}, 모양 바꿈으로 나빠진 쌍 {sw['compare']['n_worse']}, "
             f"머리 쌍 {len(sw['compare']['head'])}")
    st = static_overlaps(P, A, allp, subjects)
    st0 = {tuple(r["parts"]): r["gap_mm"] for r in static_overlaps(P, A, A["parts"], subjects)}
    st = [dict(r, before=st0.get(tuple(r["parts"]))) for r in st]
    new_ov = [r for r in st if r["gap_mm"] < 0 and (r["before"] is None or r["gap_mm"] < r["before"] - P.stop_fillet.eps)]
    _log(t0, f"같은 몸체 정적 틈 {len(st)}쌍, 새로 겹침 {len(new_ov)}")
    hl = hand_leg(P, A, allp, A["parts"])
    _log(t0, "보행 손–다리 " + ", ".join(f"{s} {v['min_mm']:.1f}" if v["min_mm"] is not None else f"{s} -"
                                    for s, v in hl["draft"].items()))
    X = {w: hd.extent(P, A["frames"], A["mounts"], w) for w in ("min", "case", "max")}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"mass": ms, "sweep": sw, "static": st, "hand_leg": hl, "hidden": hid,
                               "height": {w: X[w]["top"] - A["frames"]["sole"] for w in X},
                               "arm_length": cv.arm_length(P, A["frames"]), "head_layout": dict(X["max"]["layout"])},
                              ensure_ascii=False, indent=1,
                              default=lambda o: float(o) if isinstance(o, np.floating) else str(o)), encoding="utf-8")
    print(OUT.relative_to(ROOT))


if __name__ == "__main__":
    main()
