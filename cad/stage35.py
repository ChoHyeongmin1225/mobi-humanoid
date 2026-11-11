"""단계 3.5 외장 초안: 덮개·둥근 장갑 손·몸통·머리 둥글림을 넣은 그림을 refs 네 장과 같은 방향으로 나란히, 덮개 질량,
관절을 하나씩 훑어 덮개 틈 확인(사용자 확인 전 초안 — 모델 파일·감시 모델은 바꾸지 않는다).

    python -m cad.stage35             # 약 1분 → docs/reports/stage35/draft_compare.png, out/reports/stage35_draft.json

그림 색: 덮개·몸통·머리 테·손·발 = 짙은 회색, 브래킷 = 회색, 서보 = 검정(실제 필라멘트 색은 params covers.filament).
훑기: 관절 하나씩 0°에서 범위 끝 + 정지턱 5°까지 1° 간격(params sweep.contexts 포함). 덮개 형상과 다른 몸체 형상 사이 거리를
mj_geomDistance로 재어(상자끼리는 접촉 여유(margin)로 재면 놓치는 쌍이 있다) 틈 규칙의 2배 안으로 들어온 쌍을 모은다.
같은 팔·다리 사슬과 몸통·머리는 범위 안에서 겹치면 안 되고 틈 1.0 이상(stop_check.servo_gap_min),
다른 팔·다리와 닿는 것은 단계 2와 같이 자기 충돌 감시 몫으로 따로 적는다.
"""
from __future__ import annotations

import json
import math
import time

import mujoco
import numpy as np
from PIL import Image

from cad import ROOT, refs, render
from cad.assemblies import robot as rb
from cad.params import load
from cad.parts import covers as cv
from cad.units import MM3_PER_CM3

FIG = ROOT / "docs" / "reports" / "stage35"
OUT = ROOT / "out" / "reports" / "stage35_draft.json"
DARK = (0.22, 0.225, 0.24, 1.0)          # 그림 색(그림 설정 — 치수 아님)
COLOR = {
    "cover": (0.27, 0.275, 0.29, 1.0), "shell": DARK, "head": DARK, "hand": DARK, "foot": DARK,
    "bracket": (0.52, 0.53, 0.56, 1.0), "servo": (0.09, 0.09, 0.10, 1.0), "phone": (0.03, 0.03, 0.04, 1.0),
    "pad": (0.14, 0.14, 0.14, 1.0), "magnet": (0.6, 0.6, 0.65, 1.0), "horn": (0.55, 0.56, 0.58, 1.0),
}
VIEWS = {   # 보는 방향(물체 → 카메라), 화면 위 — refs 그림과 같게(왼쪽 옆 = 앞이 왼쪽, 위 그림 = 앞이 아래)
    "front": ((1, 0, 0), (0, 0, 1)), "back": ((-1, 0, 0), (0, 0, 1)),
    "side": ((0, 1, 0), (0, 0, 1)), "top": ((0, 0, 1), (-1, 0, 0)),
}
REF = {"front": "refs/front.png", "back": "refs/back.png", "side": "refs/left_side.png", "top": "refs/top.png"}
TITLE = {"front": "정면", "back": "뒤", "side": "왼쪽 옆", "top": "위(앞이 아래)"}
PX_PER_MM = 2.4
ISO_PX = 1300
PAD = 0.03            # 자른 그림 둘레 여백(그림 큰 변 비율)
GAP_PX = 40           # 나란히 놓은 두 그림 사이
NEAR_X = 2.0         # 틈 규칙의 이 배수 안으로 들어온 쌍만 적는다
AXIS_TOL_DEG = 5.0    # 접촉 법선이 도는 관절 축과 이 각도 안이면 '축 방향 틈'(나란히 미끄러지는 면, 관절 각과 상관없음)


def _log(t0, msg):
    print(f"[{time.time() - t0:6.1f}s] {msg}", flush=True)


def build(P):
    """(조립, 부품 전체(오른쪽·서보 포함, 모양 바꿈 적용), 덮개만, 바꾼 부품 이름 → (전, 후))."""
    A = rb.assembly(P)
    F = A["frames"]
    parts = A["parts"]
    left = cv.parts(P, F, parts)
    cov = []
    for p in left:
        cov += [p, p.mirror("r_" + p.name[2:], "r_" + p.link[2:])]
    new = cv.restyle(P, F, parts)
    new["r_forearm"] = new["l_forearm"].mirror("r_forearm", "r_forearm")
    changed = {n: (next(p for p in parts if p.name == n), q) for n, q in new.items()}
    allp = [new.get(p.name, p) for p in parts] + cov
    return A, allp, cov, changed


# ------------------------------------------------------------------ 그림
def renders(allp):
    items = [render.Item(p.name, p.solid, COLOR.get(p.kind, COLOR["bracket"])) for p in allp
             if p.kind != "keepout" and p.solid is not None]
    out = {}
    for v, (d, up) in VIEWS.items():
        img, _ = render.render_view(items, d, up, ppm=PX_PER_MM, margin=PAD)
        render.save_png(img, ROOT / "out" / "stage35" / f"draft_{v}.png")
        out[v] = img
    d, up = render.VIEWS_ROBOT["iso"]                   # 덤: 비스듬히 본 그림(refs에는 없음)
    img, _ = render.render_view(items, d, up, px=ISO_PX, margin=PAD)
    render.save_png(img, FIG / "draft_iso.png")
    return out


def _box(mask):
    rows, cols = np.where(mask.any(axis=1))[0], np.where(mask.any(axis=0))[0]
    return rows.min(), rows.max(), cols.min(), cols.max()


def ref_robot(view):
    """refs 그림에서 로봇 부분(치수선·모눈·글자를 뺀 실루엣 상자)과 그 상자."""
    rgb = np.asarray(Image.open(ROOT / REF[view]).convert("RGB"))
    m, top, bot = refs.robot_mask(rgb)
    keep = np.zeros_like(m)
    for k in range(top, bot + 1):
        for a, b in refs._runs(m[k]):
            keep[k, a:b + 1] = True
    return rgb, _box(keep)


def pair(view, model):
    """refs(왼쪽)와 초안(오른쪽)을 로봇 크기가 같게(위 그림은 폭, 나머지는 키) 맞춘 한 장."""
    rgb, (r0, r1, c0, c1) = ref_robot(view)
    mm = model.astype(float).mean(axis=2) < 250
    q0, q1, p0, p1 = _box(mm)
    s = (p1 - p0) / (c1 - c0) if view == "top" else (q1 - q0) / (r1 - r0)
    pad = int(PAD * max(r1 - r0, c1 - c0))
    ref = Image.fromarray(rgb[max(r0 - pad, 0):r1 + pad, max(c0 - pad, 0):c1 + pad])
    ref = ref.resize((max(int(ref.width * s), 1), max(int(ref.height * s), 1)), Image.LANCZOS)
    mpad = int(PAD * max(q1 - q0, p1 - p0))
    mod = Image.fromarray(model[max(q0 - mpad, 0):q1 + mpad, max(p0 - mpad, 0):p1 + mpad])
    H = max(ref.height, mod.height)
    out = Image.new("RGB", (ref.width + GAP_PX + mod.width, H), (255, 255, 255))
    out.paste(ref, (0, (H - ref.height) // 2))
    out.paste(mod, (ref.width + GAP_PX, (H - mod.height) // 2))
    return np.asarray(out), ref.width + GAP_PX // 2


def _font(size):
    from PIL import ImageFont
    from matplotlib import font_manager
    fs = [f for f in font_manager.fontManager.ttflist if f.name == "Noto Sans CJK KR" and f.weight == 400]
    return ImageFont.truetype(fs[0].fname, size, index=1) if fs else ImageFont.load_default()


def _labelled(im, split, v, font):
    from PIL import ImageDraw
    head = int(font.size * 1.8)
    out = Image.new("RGB", (im.shape[1], im.shape[0] + head), (255, 255, 255))
    out.paste(Image.fromarray(im), (0, head))
    dr = ImageDraw.Draw(out)
    dr.text((0, 0), f"refs — {TITLE[v]}", fill=(30, 30, 30), font=font)
    dr.text((split + GAP_PX // 2, 0), f"초안 — {TITLE[v]}", fill=(30, 30, 30), font=font)
    return out


def compare_figure(imgs, path):
    """정면·뒤(윗줄), 옆·위(아랫줄). 정면·뒤·옆은 같은 축척(키를 맞춤)이라 줄 높이가 같다."""
    from PIL import ImageDraw
    pairs = {v: pair(v, imgs[v]) for v in VIEWS}
    font = _font(30)
    lab = {v: _labelled(im, split, v, font) for v, (im, split) in pairs.items()}
    for v, im in lab.items():
        im.save(FIG / f"draft_{v}.png", optimize=True)
    rows = [("front", "back"), ("side", "top")]
    sep = GAP_PX * 2
    widths = [sum(lab[v].width for v in row) + sep * (len(row) - 1) for row in rows]
    heights = [max(lab[v].height for v in row) for row in rows]
    title_h = int(font.size * 2.2)
    W, H = max(widths), title_h + sum(heights) + sep * (len(rows) - 1)
    fig = Image.new("RGB", (W, H), (255, 255, 255))
    ImageDraw.Draw(fig).text((0, 0), "단계 3.5 외장 초안(확인용) — refs와 같은 방향, 로봇 크기를 맞춰 나란히(위 그림은 폭, 나머지는 키). "
                             "덮개·몸통·머리 테·손은 짙은 회색, 브래킷 회색, 서보 검정", fill=(0, 0, 0), font=font)
    y = title_h
    for row, h in zip(rows, heights):
        x = 0
        for v in row:
            fig.paste(lab[v], (x, y + (h - lab[v].height) // 2))
            x += lab[v].width + sep
        y += h + sep
    fig.save(path, optimize=True)


# ------------------------------------------------------------------ 질량
def masses(P, cov, changed):
    rho = P.print.density / MM3_PER_CM3
    rows = []
    for p in cov:
        if p.name.startswith("r_"):
            continue
        v = p.solid.volume
        rows.append({"part": p.name, "link": p.link, "g_each": v * rho, "g_pair": 2 * v * rho,
                     "size_mm": [round(s, 1) for s in p.add[0].size]})
    delta = []
    for n, (a, b) in changed.items():
        if n.startswith("r_"):
            continue
        fill = P.print.fill.get(a.kind, P.print.fill.bracket)
        k = 2 if n.startswith("l_") else 1
        delta.append({"part": n, "fill": fill, "count": k, "dg": k * (b.solid.volume - a.solid.volume) * rho * fill})
    cg, rg = sum(r["g_pair"] for r in rows), sum(d["dg"] for d in delta)
    return {"covers": rows, "restyle": delta, "covers_g": cg, "restyle_g": rg, "total_g": cg + rg,
            "max_g": P.exterior.cover_max_g}


# ------------------------------------------------------------------ 훑기
def sweep(P, A, allp):
    from sim.scripts import gen_mjcf2 as g2, sweep2
    gap = P.stop_check.servo_gap_min
    ms = {p.name: A["masses"].get(p.name, 0.0) for p in allp}
    m = mujoco.MjModel.from_xml_string(g2.to_xml(P, A["links"], allp, ms, name="stage35_draft"))
    d = mujoco.MjData(m)
    names = [m.geom(i).name for i in range(m.ngeom)]
    body = m.geom_bodyid
    solid = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
    cov = np.array([i for i in range(m.ngeom) if "cover" in names[i]])
    oth = np.array([i for i in range(m.ngeom) if solid[i]])
    reach = NEAR_X * gap * g2.MM
    ft = np.zeros(6)

    def near(axis):
        """덮개 형상 ~ 다른 몸체 형상 거리(mj_geomDistance, 경계 구로 먼저 거른다) → {(몸체, 몸체, 부품, 부품): (mm, 축 방향?)}."""
        x, rb = d.geom_xpos, m.geom_rbound
        dd = np.linalg.norm(x[cov][:, None, :] - x[oth][None, :, :], axis=2) - rb[cov][:, None] - rb[oth][None, :]
        out = {}
        for a, b in zip(*np.where(dd < reach)):
            ga, gb = int(cov[a]), int(oth[b])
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
        own = cls in ("same", "torso")              # 같은 사슬·몸통·머리: 범위 안 겹침 0, 틈 1.0 이상
        rec["ok"] = (not own) or (low >= gap - P.stop_fillet.eps)
        rows.append(rec)
    return {"rows": rows, "n_fail": sum(not r["ok"] for r in rows),
            "n_other_limb": sum(r["class"] not in ("same", "torso") for r in rows), "gap_rule_mm": gap}


def main():
    t0 = time.time()
    P = load()
    A, allp, cov, changed = build(P)
    _log(t0, f"부품 {len(allp)}개(덮개 {len(cov)})")
    FIG.mkdir(parents=True, exist_ok=True)
    imgs = renders(allp)
    _log(t0, "렌더")
    compare_figure(imgs, FIG / "draft_compare.png")
    _log(t0, "비교 그림")
    ms = masses(P, cov, changed)
    _log(t0, f"질량 덮개 {ms['covers_g']:.1f} g, 모양 바꿈 {ms['restyle_g']:+.1f} g, 합 {ms['total_g']:.1f} g (상한 {ms['max_g']})")
    sw = sweep(P, A, allp)
    _log(t0, f"훑기: 덮개 쌍 {len(sw['rows'])}, 같은 사슬·몸통 문제 {sw['n_fail']}, 다른 팔·다리 {sw['n_other_limb']}")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"mass": ms, "sweep": sw}, ensure_ascii=False, indent=1,
                              default=lambda o: float(o) if isinstance(o, np.floating) else str(o)), encoding="utf-8")
    print(OUT.relative_to(ROOT))


if __name__ == "__main__":
    main()
