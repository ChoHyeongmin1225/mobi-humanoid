"""단계 3.7 그림(sim/stage3/stage37.py·sim/scripts/stops37.py 결과 → docs/reports/stage37/).

    python -m sim.stage3.stage37_report

    python -m sim.stage3.stage37_report guard      # guard_views.png·guard_zoom.png(가드 전후 앞·옆·뒤, 가까이)

- knee_protect.png: 고관절 피치 × 발목 피치마다 무릎을 0°에서 굽혀 갈 때 서보(몸체·혼)에 무릎 건너편 부품이 처음 닿는(틈 0) 무릎 각
  (108° = 정지턱까지 안 닿음). 범위 안에서도 설계상 1 mm보다 가깝게 지나가는 쌍(무릎 서보–허벅지 앞 가로대 등)이 있어 1 mm가 아니라
  닿음으로 본다. 토크 끈 무너짐에서 왼다리가 지나간 길(끄기 자세·서 있다 전원이 끊김)을 겹친다.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load

FIG_DIR = ROOT / "docs" / "reports" / "stage37"
OUT = ROOT / "out" / "reports" / "stage37.json"


def protect_map(P, hip_step=2.0, ank_step=2.0, knee_step=1.0):
    """(고관절, 발목) → 서보에 처음 닿는(틈 < 0) 무릎 각(없으면 정지턱 각)과 그 쌍."""
    from sim.scripts import stops34 as S
    from sim.scripts import stops37 as s37
    M = S.Model(P)
    m, d = M.m, M.d
    pairs = s37.pairs_for(M, "l_knee")
    A = np.array([a for a, _ in pairs])
    B = np.array([b for _, b in pairs])
    rb = (m.geom_rbound[A] + m.geom_rbound[B]) * 1000.0
    adr = [m.jnt_qposadr[m.joint(k).id] for k in ("l_knee", "l_hip_pitch", "l_ankle_pitch")]
    mg = float(P.stage2_checks.stop_margin)
    hl, hh = P.joint_ranges.l_hip_pitch
    al, ah = P.joint_ranges.l_ankle_pitch
    stop = float(P.joint_ranges.l_knee[1]) + mg
    hips = np.arange(hl - mg, hh + mg + 1e-9, hip_step)
    anks = np.arange(al - mg, ah + mg + 1e-9, ank_step)
    knees = np.arange(0.0, stop + 1e-9, knee_step)
    gmin = 0.0
    ft = np.zeros(6)
    K = np.full((len(anks), len(hips)), stop)
    who = {}
    for i, a in enumerate(anks):
        for j, h in enumerate(hips):
            s37._set(m, d, adr, [0.0, h, a])
            ref = {}
            cen = np.linalg.norm(d.geom_xpos[A] - d.geom_xpos[B], axis=1) * 1000.0 - rb
            for q in np.nonzero(cen < 80.0)[0]:
                ref[int(q)] = mujoco.mj_geomDistance(m, d, int(A[q]), int(B[q]), 0.08, ft) * 1000.0
            for k in knees[1:]:
                s37._set(m, d, adr, [float(k), h, a])
                cen = np.linalg.norm(d.geom_xpos[A] - d.geom_xpos[B], axis=1) * 1000.0 - rb
                hit = None
                for q in np.nonzero(cen < gmin + 1.0)[0]:
                    v = mujoco.mj_geomDistance(m, d, int(A[q]), int(B[q]), 0.006, ft) * 1000.0
                    if v < gmin and abs(v - ref.get(int(q), 99.0)) > 0.05:
                        hit = (M.name(int(A[q])), M.name(int(B[q])))
                        break
                if hit:
                    K[i, j] = float(k)
                    who[hit] = who.get(hit, 0) + 1
                    break
    return hips, anks, K, stop, who


def fig_protect(P, R):
    import matplotlib.pyplot as plt
    from sim.stage3.recheck36_report import _font
    _font()
    hips, anks, K, stop, who = protect_map(P)
    fig, ax = plt.subplots(figsize=(9.8, 6.4), dpi=130)
    im = ax.pcolormesh(hips, anks, K, cmap="viridis", vmin=60, vmax=stop, shading="nearest")
    cs = ax.contour(hips, anks, K, levels=[90, 100, 103, 107.5], colors=["w", "w", "orange", "red"], linewidths=[0.6, 0.6, 1.2, 1.2])
    ax.clabel(cs, fmt={90: "90°", 100: "100°", 103: "103°(범위 끝)", 107.5: "108°(정지턱)"}, fontsize=7)
    fig.colorbar(im, ax=ax, label="서보에 처음 닿는 무릎 각 °(108 = 정지턱까지 안 닿음)")
    rows = R.get("collapse", {}).get("rows", [])
    for r in rows:
        if r.get("phone") != "max" or not r.get("path_l"):
            continue
        p = np.array(r["path_l"])
        if r["start"] == "shutdown":
            ax.plot(p[:, 0], p[:, 2], "-", color="tab:orange", lw=1.0, alpha=0.9, label="끄기 자세에서 토크 끔(밀기 5가지)" if r["push"] == "none" else None)
        else:
            ax.plot(p[:, 0], p[:, 2], "--", color="tab:red", lw=1.0, alpha=0.9, label="서 있다 전원이 끊김(참고, 밀기 5가지)" if r["push"] == "none" else None)
    sp = P.safety.shutdown_pose
    ax.plot([sp.hip_pitch], [sp.ankle_pitch], "o", color="tab:orange", ms=6, label="끄기 자세(−40·75·−35)")
    lo, hi = P.joint_ranges.l_ankle_pitch
    for v in (lo, hi):
        ax.axhline(v, color="0.6", lw=0.6, ls=":")
    hl, hh = P.joint_ranges.l_hip_pitch
    for v in (hl, hh):
        ax.axvline(v, color="0.6", lw=0.6, ls=":")
    ax.set_xlabel("고관절 피치 °(− = 다리 앞으로)")
    ax.set_ylabel("발목 피치 °(− = 발끝 듦)")
    ax.set_title("무릎을 굽혀 갈 때 서보에 처음 닿는 무릎 각(왼다리, 단계 2 MJCF 부품 상자)")
    ax.legend(loc="upper right", fontsize=7, framealpha=0.85)
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    out = FIG_DIR / "knee_protect.png"
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)
    top = sorted(who.items(), key=lambda kv: -kv[1])[:6]
    return {"png": str(out.relative_to(ROOT)), "cells": int(K.size), "safe_cells": int((K >= stop).sum()),
            "min_knee": float(K.min()), "pairs_first": [[list(k), v] for k, v in top]}


def _params_before(P):
    """가드·범퍼·뒤꿈치 홈을 뺀 params 임시본(같은 저장소 값에서 leg.hip_roll_guard false, foot_parts.heel_notch depth 0)."""
    import re
    import tempfile
    t = P.file.read_text(encoding="utf-8")
    t = re.sub(r"^  hip_roll_guard: true", "  hip_roll_guard: false", t, count=1, flags=re.M)
    t = re.sub(r"heel_notch: \{depth: [0-9.]+,", "heel_notch: {depth: 0.0,", t, count=1)
    f = Path(tempfile.mkdtemp(prefix="p37_")) / "robot.yaml"
    f.write_text(t, encoding="utf-8")
    return load(f)


def fig_guard(P):
    """고관절 롤 서보 가드 전후(SPEC v1.13 답 1: 앞·옆·뒤 렌더): 위 줄 = 가드 전(3.7 중간), 아래 줄 = 가드 뒤, 같은 축척·실제 색(한 색).
    둘째 그림 = 왼쪽 고관절~발 가까이(옆·뒤·아래 뒤 3/4) — 가드·범퍼만 주황으로 칠해 자리를 보인다(실물은 같은 색)."""
    from cad import figures, render
    from cad import stage35_skeleton as sk
    from cad.assemblies import robot as rb
    from cad.parts.stops import guard_entries
    from cad.parts.prim import Prim
    Pb = _params_before(P)
    rows = {}
    for tag, PP in (("가드 전", Pb), ("가드 뒤", P)):
        A = rb.assembly(PP)
        parts, solids, items = sk.scene(PP, A, sk.walk_pose(PP), sk.REAL_COLOR)
        rows[tag] = (A, parts, solids, items)
    bounds = sk._bounds(rows["가드 뒤"][2])
    dirs = sk.view_dirs()
    names = {"front": "정면", "side": "옆(왼쪽)", "back": "뒤"}
    panels = []
    for tag in ("가드 전", "가드 뒤"):
        for v in ("front", "side", "back"):
            d, up = dirs[v]
            img, info = render.render_view(rows[tag][3], d, up, ppm=sk.PPM, margin=sk.PAD, bounds=bounds)
            panels.append((img, f"{tag} — {names[v]}", None))
    out1 = figures.panel_sheet(panels, FIG_DIR / "guard_views.png", "고관절 롤 서보 가드 전후(실제 색 — 가드·범퍼는 출력물과 같은 색)", ncols=3,
                               note="정면에서 가드는 롤 서보 뒤·아래에 숨는다. 옆·뒤에서 고관절 아래 뒤로 보이는 판·덩어리와 발목 묶음 뒤 날개가 더한 것. "
                                    "발 뒤꿈치 안쪽 2/3는 4.5 mm 짧다(고무 패드는 1.5 mm).")
    # 가까이: 가드 전 모양(회색) + 가드·범퍼 상자(주황)
    A0, parts0, solids0, items0 = rows["가드 전"]
    hi = (0.95, 0.55, 0.15, 1.0)
    extra = []
    angles = sk.walk_pose(P)
    links = rb.assembly(P)["links"]
    for base in ("hip_roll_link", "ankle_link"):
        for s in ("l",):
            for k, e in enumerate(guard_entries(P, f"{s}_{base}")):
                (x0, y0, z0), (x1, y1, z1) = e
                pr = Prim.box((float(x0), float(y0), float(z0)), (float(x1), float(y1), float(z1)))
                sol = sk.posed_solid(SimpleNamespace(solid=pr.solid(), link=f"{s}_{base}"), links, angles)
                extra.append(render.Item(f"guard{base}{k}", sol, hi))
    items_z = [it for it in items0 if it.name.startswith(("l_", "base", "torso"))] + extra
    lo = np.array([-80.0, -5.0, -180.0])
    up_ = np.array([45.0, 80.0, 40.0])
    zoom = []
    az = math.radians(150.0)
    for title, d in (("옆(왼쪽)", (0, 1, 0)), ("뒤", (-1, 0, 0)), ("뒤 아래 3/4", (math.cos(az) * 0.8, math.sin(az) * 0.8, -0.6))):
        img, info = render.render_view(items_z, d, (0, 0, 1), ppm=sk.PPM * 1.6, margin=0.03, bounds=(lo, up_))
        zoom.append((img, f"가드 자리 — {title}", None))
    for title, d in (("옆(왼쪽)", (0, 1, 0)), ("뒤", (-1, 0, 0))):
        img, info = render.render_view([it for it in rows["가드 뒤"][3] if it.name.startswith(("l_", "base", "torso"))], d, (0, 0, 1),
                                       ppm=sk.PPM * 1.6, margin=0.03, bounds=(lo, up_))
        zoom.append((img, f"가드 뒤 실제 색 — {title}", None))
    out2 = figures.panel_sheet(zoom, FIG_DIR / "guard_zoom.png", "왼쪽 고관절~발 가까이: 롤 링크 가드·발목 묶음 뒤 날개(주황 = 더한 상자)", ncols=3,
                               note="주황: 롤 서보 아래·뒤 계단 판(고관절 피치 +35°에서 무릎 서보가 지나는 원 밖 1 mm를 따라 뒤는 깊고 앞은 얕다)·"
                                    "뒤 덩어리·뒤판, 발목 피치 서보 뒤 날개(케이블 홈은 비움). 아래 줄은 같은 자리를 실제 색으로.")
    return {"views": str(out1), "zoom": str(out2)}


REF = {"front": FIG_DIR / "ref_front_v014.png", "back": FIG_DIR / "ref_back_v014.png"}
DIFF_TOL = 24                                      # 색 차이(0~255)가 이보다 크면 바뀐 픽셀
SIL_TOL = 12                                       # 배경과 이만큼 다르면 로봇(윤곽 판정)


def _render(PP, view, bounds=None):
    from cad import render
    from cad import stage35_skeleton as sk
    from cad.assemblies import robot as rb
    A = rb.assembly(PP)
    parts, solids, items = sk.scene(PP, A, sk.walk_pose(PP), sk.REAL_COLOR)
    if bounds is None:
        bounds = sk._bounds(solids)
    d, up = sk.view_dirs()[view]
    img, info = render.render_view(items, d, up, ppm=sk.PPM, margin=sk.PAD, bounds=bounds)
    return np.asarray(img)[..., :3].astype(np.uint8), bounds


def front_reference(params_path):
    """정면 기준 그림을 다시 만든다(한 번만 — v0.14 모양 params로): docs/reports/stage37/ref_{front,back}_v014.png와 그림 범위(json).
    python -m sim.stage3.stage37_report front-ref 경로"""
    from PIL import Image
    PP = load(params_path)
    bounds = None
    for v, path in REF.items():
        img, bounds = _render(PP, v, bounds)
        Image.fromarray(img).save(path)
    (FIG_DIR / "ref_bounds_v014.json").write_text(json.dumps([[float(x) for x in b] for b in bounds]), encoding="utf-8")
    return {k: str(v.relative_to(ROOT)) for k, v in REF.items()}


def fig_front(P):
    """정면 기준(SPEC v1.15 8장 외장): v0.14 모양 기준 그림과 지금 모양의 정면·뒤 렌더(실제 색, 보행 기본 자세, 5 px/mm)를 견줘
    바뀐 픽셀이 이어진 덩어리(곳)마다 새로 보이는 넓이 mm²와, 배경 ↔ 로봇이 바뀐 넓이(윤곽 — 부품 사이 틈이 메워진 것 포함)를 낸다.
    front_before_after.png(기준·지금·바뀐 곳 빨강), front_places.png(곳마다 가까이)."""
    from PIL import Image
    from scipy import ndimage
    from cad import figures
    from cad import stage35_skeleton as sk
    bounds = tuple(np.array(b) for b in json.loads((FIG_DIR / "ref_bounds_v014.json").read_text(encoding="utf-8")))
    px2 = sk.PPM * sk.PPM
    out = {}
    for v in ("front", "back"):
        x0 = np.asarray(Image.open(REF[v]).convert("RGB"))
        x1, _ = _render(P, v, bounds)
        assert x0.shape == x1.shape, (x0.shape, x1.shape)
        bg = x0[2, 2].astype(int)
        s0 = np.abs(x0.astype(int) - bg).max(axis=-1) > SIL_TOL
        s1 = np.abs(x1.astype(int) - bg).max(axis=-1) > SIL_TOL
        bad = np.abs(x0.astype(int) - x1.astype(int)).max(axis=-1) > DIFF_TOL
        lab, n = ndimage.label(ndimage.binary_dilation(bad, iterations=3))
        Hh, Ww = bad.shape
        places = []
        for i in range(1, n + 1):
            mk = (lab == i) & bad
            if mk.sum() < 8:
                continue
            ys, xs = np.nonzero(mk)
            places.append({"area_mm2": round(float(mk.sum()) / px2, 1), "outline_mm2": round(float(((s0 != s1) & mk).sum()) / px2, 1),
                           "box_px": [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())],
                           "size_mm": [round((xs.max() - xs.min() + 1) / sk.PPM, 1), round((ys.max() - ys.min() + 1) / sk.PPM, 1)],
                           "center_frac": [round(float(xs.mean()) / Ww, 3), round(float(ys.mean()) / Hh, 3)]})
        places.sort(key=lambda r: -r["area_mm2"])
        vis = x1.copy()
        vis[bad] = (255, 40, 40)
        nm = {"front": "정면", "back": "뒤"}[v]
        f1 = figures.panel_sheet([(x0, f"{nm} — 기준(v0.14)", None), (x1, f"{nm} — 지금", None), (vis, f"{nm} — 바뀐 곳(빨강)", None)],
                                 FIG_DIR / f"{v}_before_after.png", f"{nm} 렌더 전후(실제 색, 보행 기본 자세)", ncols=3, cell_in=7.0)
        zoom = []
        for k, r in enumerate(places[:8]):
            xa, ya, xb, yb = r["box_px"]
            pad = 40
            xa, ya, xb, yb = max(0, xa - pad), max(0, ya - pad), min(Ww, xb + pad), min(Hh, yb + pad)
            crop = np.concatenate([x0[ya:yb, xa:xb], x1[ya:yb, xa:xb], vis[ya:yb, xa:xb]], axis=1)
            zoom.append((crop, f"곳 {k + 1}: {r['area_mm2']} mm²(기준 · 지금 · 바뀐 곳)", None))
        f2 = figures.panel_sheet(zoom, FIG_DIR / f"{v}_places.png", f"{nm}에서 바뀐 곳 가까이(넓은 순)", ncols=2) if zoom else None
        out[v] = {"places": places, "n_places": len(places), "total_mm2": round(sum(r["area_mm2"] for r in places), 1),
                  "png": str((FIG_DIR / f"{v}_before_after.png").relative_to(ROOT)),
                  "places_png": None if f2 is None else str((FIG_DIR / f"{v}_places.png").relative_to(ROOT))}
    return out


def fig_stops(P):
    """다시 푼 정지턱 자리(주황 = 정지턱·선반 상자, 나머지는 실제 색): 왼쪽 다리(옆·뒤 3/4·앞 3/4), 발목, 어깨 선반(정면·뒤·위 3/4), 목 뒤."""
    from cad import figures, render
    from cad import stage35_skeleton as sk
    from cad.assemblies import robot as rb
    from cad.parts.stops import stop_prims
    A = rb.assembly(P)
    angles = sk.walk_pose(P)
    parts, solids, items = sk.scene(P, A, angles, sk.REAL_COLOR)
    hi = (0.95, 0.55, 0.15, 1.0)
    extra = []
    pick = {"l_thigh": None, "l_hip_roll_link": range(0, 8), "l_hip_yaw_link": None, "l_ankle_link": None, "neck_bracket": range(10, 14),
            "l_shoulder": range(2, 4)}
    by = {p.name: p for p in A["parts"]}
    for name, idx in pick.items():
        pr = stop_prims(P, name)
        n_guard = len(pr) - len(P.stops[name])
        pr = pr[:len(pr) - n_guard] if n_guard > 0 else pr
        for k, q in enumerate(pr):
            if idx is not None and k not in idx:
                continue
            sol = sk.posed_solid(SimpleNamespace(solid=q.solid(), link=by[name].link), A["links"], angles)
            extra.append(render.Item(f"stop_{name}_{k}", sol, hi))
    from cad.parts.prim import Prim
    for k, (a_, b_) in enumerate(P.hip_roll_guard.get("l_hip_roll_link_top", ()) or ()):      # v0.15 4차: 두 다리 사이 막이(안쪽 옆판 윗 끝 + 모서리 띠)
        sol = sk.posed_solid(SimpleNamespace(solid=Prim.box(tuple(a_), tuple(b_)).solid(), link=by["l_hip_roll_link"].link), A["links"], angles)
        extra.append(render.Item(f"stop_legs_guard_{k}", sol, hi))
    for side in ("l", "r"):
        p = by.get(f"{side}_shoulder_shelf")
        if p is not None:
            extra.append(render.Item(f"shelf_{side}", sk.posed_solid(SimpleNamespace(solid=p.solid, link=p.link), A["links"], angles), hi))
    keep = [it for it in items if not it.name.endswith("_shoulder_shelf")]
    leg = [it for it in keep if it.name.startswith(("l_", "base", "torso"))] + [e for e in extra if "shelf" not in e.name]
    lo, up_ = np.array([-80.0, -5.0, -180.0]), np.array([65.0, 80.0, 45.0])
    panels = []
    az = math.radians(150.0)
    for title, d in (("왼쪽 다리 — 옆", (0, 1, 0)), ("뒤 아래 3/4", (math.cos(az) * 0.8, math.sin(az) * 0.8, -0.6)),
                     ("앞 바깥 3/4", (0.6, 0.75, 0.25))):
        img, info = render.render_view(leg, d, (0, 0, 1), ppm=sk.PPM * 1.6, margin=0.03, bounds=(lo, up_))
        panels.append((img, title, None))
    arm = keep + extra
    lo2, up2 = np.array([-60.0, 20.0, 40.0]), np.array([60.0, 135.0, 175.0])
    for title, d in (("어깨 선반·목 — 정면", (1, 0, 0)), ("뒤", (-1, 0, 0)), ("위 바깥 3/4", (0.45, 0.6, 0.66))):
        img, info = render.render_view(arm, d, (0, 0, 1), ppm=sk.PPM * 1.6, margin=0.03, bounds=(lo2, up2))
        panels.append((img, title, None))
    out = figures.panel_sheet(panels, FIG_DIR / "stops_v015.png", "다시 푼 정지턱 자리(주황 = 정지턱·선반 — 실물은 같은 색)", ncols=3,
                              note="다리: 허벅지 옆판 뒤 웹(무릎 +·고관절 피치 +), 롤 링크 옆판 겹침 덩어리·덮개 받침 웹·홈 채움 덧판·안쪽 옆판 윗 끝 막이(두 다리 사이), 요 링크 뒤 덩어리·바깥 팔, "
                                   "발목 묶음 뒤 덧댐(발끝 내림)·롤 서보 윗판 위 덩어리(발끝 듦). 위: 몸통 옆 선반(위팔 가로판이 끝면에 닿음), 어깨판 날개, 목 브래킷 뒤 계단 받침.")
    return {"png": str((FIG_DIR / "stops_v015.png").relative_to(ROOT))}


def fig_legs_guard(P):
    """두 다리 사이 막이(v0.15 4차, 스스로 정한 것 29): 안쪽 옆판 윗 끝 + 모서리 띠를 주황으로 — 뒤에서 본 고관절(보행 기본 자세),
    두 다리가 벌어지고 발끝이 바깥으로 돈 자세(고관절 롤 27°·21° 바깥, 요 18.6°·11.9° — 막이끼리 처음 닿는 자세)를 뒤 위·위에서."""
    from cad import figures, render
    from cad import stage35_skeleton as sk
    from cad.assemblies import robot as rb
    from cad.parts.prim import Prim
    A = rb.assembly(P)
    by = {p.name: p for p in A["parts"]}
    hi = (0.95, 0.55, 0.15, 1.0)
    pick = ("hip_yaw", "hip_roll", "hip_pitch", "base", "torso", "thigh")
    spread = dict(sk.walk_pose(P))
    spread.update({"l_hip_yaw": 18.6, "r_hip_yaw": -11.9, "l_hip_roll": 27.0, "r_hip_roll": -21.0})

    def items_for(angles):
        parts, solids, items = sk.scene(P, A, angles, sk.REAL_COLOR)
        keep = [it for it in items if any(k in it.name for k in pick)]
        for side in ("l", "r"):
            link = by[f"{side}_hip_roll_link"].link
            for k, (a_, b_) in enumerate(P.hip_roll_guard.get("l_hip_roll_link_top", ()) or ()):
                a2, b2 = list(a_), list(b_)
                if side == "r":                                    # 오른쪽은 거울(y 부호)
                    a2[1], b2[1] = -b_[1], -a_[1]
                sol = sk.posed_solid(SimpleNamespace(solid=Prim.box(tuple(a2), tuple(b2)).solid(), link=link), A["links"], angles)
                keep.append(render.Item(f"legs_guard_{side}_{k}", sol, hi))
        return keep

    lo, up_ = np.array([-80.0, -62.0, -50.0]), np.array([30.0, 62.0, 45.0])
    panels = []
    for title, angles, d in (("보행 기본 자세 — 뒤에서", sk.walk_pose(P), (-1, 0, 0)),
                             ("벌어지고 발끝이 바깥으로 돈 자세(막이끼리 처음 닿음) — 뒤 위에서", spread, (-0.8, 0, 0.6)),
                             ("같은 자세 — 위에서(몸통 가림)", spread, (-0.25, 0, 0.97))):
        its = items_for(angles)
        if "위에서(" in title:
            its = [it for it in its if not it.name.startswith(("base", "torso"))]
        img, info = render.render_view(its, d, (0, 0, 1), ppm=sk.PPM * 1.6, margin=0.03, bounds=(lo, up_))
        panels.append((img, title, None))
    figures.panel_sheet(panels, FIG_DIR / "legs_guard.png", "두 다리 사이 막이(주황 — 실물은 같은 색): 롤 서보 안쪽 옆판 윗 끝을 서보 윗면까지 + 모서리 띠", ncols=3,
                        note="두 다리가 함께 벌어지고 발끝이 바깥으로 돌면 좌·우 고관절 롤 서보의 위 안쪽 모서리가 마주 본다. 3차까지는 옆판이 서보 윗면보다 4 mm 낮아 "
                             "서보 모서리끼리 먼저 닿을 수 있었다. 지금은 막이(출력물)끼리 먼저 닿고 그때 서보끼리 5 mm 넘게 떨어져 있다.")
    return {"png": str((FIG_DIR / "legs_guard.png").relative_to(ROOT))}


# ---------------------------------------------------------------- 보고서 표(out/reports/stage37.json → out/reports/stage37_tables.md)
TABLES = ROOT / "out" / "reports" / "stage37_tables.md"
KNOWN = {"l_shoulder_pitch:hi", "l_shoulder_pitch:lo", "l_hip_roll:hi", "l_hip_yaw:lo"}     # 알려진 예외(docs/DECISIONS.md 스스로 정한 것 27·30·31)
MODEL_KO = {"judge": "판정 모델(스프링)", "constraint": "참고: v1.14 구속", "default": "참고: 기본 접촉(20 ms)", "3.6": "3.6 모델(바닥만 닿음)"}
SERVO_KO = {"l_shoulder_roll_servo": "어깨 롤", "l_shoulder_pitch_servo": "어깨 피치", "l_elbow_servo": "팔꿈치", "l_knee_servo": "무릎",
            "l_ankle_roll_servo": "발목 롤", "l_ankle_pitch_servo": "발목 피치", "l_hip_pitch_servo": "고관절 피치", "l_hip_roll_servo": "고관절 롤",
            "l_hip_yaw_servo": "고관절 요", "neck_pan_servo": "목 팬", "neck_tilt_servo": "목 틸트"}


CASE_KO = {"shutdown": "끄기 자세", "stand": "서 있다 끊김"}
PUSH_KO = {"none": "밀기 없음", "front": "앞으로", "back": "뒤로", "left": "왼쪽으로", "right": "오른쪽으로"}
PHONE_KO = {"max": "가장 큰 폰", "case": "1호기 어림 폰"}


def servo_pair_ko(pair) -> str:
    """서보 geom 이름 둘 → '왼 고관절 롤 ↔ 오른 고관절 롤'."""
    def one(n):
        part = n.rsplit("__", 1)[0]
        side = {"l_": "왼 ", "r_": "오른 "}.get(part[:2], "")
        base = part[2:] if side else part
        for suf, ko in (("_servo", ""), ("_horn", " 혼"), ("_idler", " 아이들러")):
            if base.endswith(suf):
                return side + SERVO_KO.get("l_" + base[:-len(suf)] + "_servo", SERVO_KO.get(base[:-len(suf)] + "_servo", base)) + ko
        return side + base
    return f"{one(pair[0])} ↔ {one(pair[1])}"


def stop_ko(k: str) -> str:
    from sim.scripts import stops34 as S
    j, d = k.split(":")
    if j == "l_shoulder_shelf":
        return "어깨 롤 − (선반)"
    if k == "l_shoulder_roll:lo":
        return "어깨 롤 − (날개)"
    return f"{S.NAMES.get(j, j)} {'+' if d == 'hi' else '−'}"


def _big(q) -> bool:
    """'큰 초과'(SPEC v1.16 11장): 무너짐 최대나 넘어짐 95%에서 1.5, 가장 나쁜 넘어짐에서 2.0을 넘음."""
    return bool(q.get("ratio_collapse", 0) > 1.5 or q.get("ratio_p95", 0) > 1.5 or q.get("ratio_max", 0) > 2.0)


def _verdict(k, q) -> str:
    if q.get("ok"):
        return "✓"
    if k in KNOWN:
        return "**알려진 예외" + (", 큰 초과**" if _big(q) else "**")
    return "✗"


def _f(x, n=2):
    return "–" if x is None else f"{x:.{n}f}"


def tables(P=None, R=None, write=True) -> dict:
    """보고서에 붙일 표를 결과 파일에서 뽑는다(손으로 옮겨 적지 않게). 이름 → md."""
    P = P or load()
    R = R or json.loads(OUT.read_text(encoding="utf-8"))
    L = R["loads14"]
    T = {}
    # 1. 판정 모델에 들어간 정지턱 단단함
    lim = R["collapse_judge"]["judge_info"]["limits"]
    rows = ["| 정지턱 | 정지 각 | K N·m/rad | √(I÷K) ms | 판정 모델에서 |", "| --- | --- | --- | --- | --- |"]
    for k in L["stops"]:
        e = lim.get(k)
        if k == "l_shoulder_shelf:lo":
            rows.append(f"| {stop_ko(k)} | −9.8° | 면 안 누름 {L['stops'][k]['r_mm']:.1f} mm 지렛대 | – | 접촉(구속 2 ms) |")
            continue
        if not e:
            continue
        kind = {"spring": "스프링(감쇠 0)", "constraint": "구속 2 ms"}.get(e["kind"], e["kind"])
        K = "판 속 받침(처짐 0)" if e["K_nm_rad"] is None else f"{e['K_nm_rad']:,.0f}"
        rows.append(f"| {stop_ko(k)} | {e['stop_deg']:g}° | {K} | {e['sqrt_I_over_K_ms']:.2f} | {kind} |")
    T["limits"] = "\n".join(rows)
    # 2. ② 토크 끈 무너짐 20번
    rows = ["| 모델 | 걸린 번 | 서보끼리 | 발·발목 묶음 → 롤 서보 | 가드 ↔ 서보 몸체 | 무릎 최대 | 서보끼리 가장 가까운 거리 |", "| --- | --- | --- | --- | --- | --- | --- |"]
    for mdl in ("judge", "constraint", "default"):
        c = R.get(f"collapse_{mdl}")
        if not c:
            continue
        kmax = max(max(r["extremes"].get("l_knee", [0, 0])[1], r["extremes"].get("r_knee", [0, 0])[1]) for r in c["rows"])
        b = "**" if mdl == "judge" else ""
        nr = c.get("servo_near") or {}
        near = "–"
        if nr.get("closest"):
            e = nr["closest"][0]
            near = f"{e['mm']:.2f} mm({servo_pair_ko(e['pair'])}), 3 mm 안 {nr['n_under_3mm']}번"
        elif nr:
            near = f"{nr.get('cap_mm', 6):g} mm 밖"
        rows.append(f"| {b}{MODEL_KO[mdl]}{b} | {b}{c['n_bad']}/{len(c['rows'])}{b} | {c['n_bad_servo_servo']} | {c['n_bad_foot_roll_servo']} | "
                    f"{c['n_bad_guard_servo']} | {kmax:.1f}° | {near} |")
    T["collapse"] = "\n".join(rows)
    cj = R.get("collapse_judge") or {}
    if (cj.get("servo_near") or {}).get("closest"):
        T["near"] = "\n".join(["| 가까운 순 | 서보 쌍 | 거리 mm | 경우 | 그때 고관절 요(왼·오른)·롤(왼·오른) |", "| --- | --- | --- | --- | --- |"] + [
            f"| {i + 1} | {servo_pair_ko(e['pair'])} | {e['mm']:.2f} | {CASE_KO.get(e['case']['start'], e['case']['start'])}·{PUSH_KO.get(e['case']['push'], e['case']['push'])}·"
            f"{PHONE_KO.get(e['case']['phone'], e['case']['phone'])} | {e['pose'].get('l_hip_yaw')}·{e['pose'].get('r_hip_yaw')} / {e['pose'].get('l_hip_roll')}·{e['pose'].get('r_hip_roll')} |"
            for i, e in enumerate(cj["servo_near"]["closest"])])
    # 3. 정지턱 하중(판정 모델)
    rows = ["| 정지턱 | 서보 N·m | 무너짐 최대 | 넘어짐 95% | 넘어짐 최대 | 응력 비(무너짐·95%·최대) | 처짐 mm(무너짐·95%) / 서보 틈 | 판정 |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for k, v in L["stops"].items():
        q = v["judge"]
        gap = "–" if v["servo_gap_mm"] is None else f"{v['servo_gap_mm']:g}"
        rows.append(f"| {stop_ko(k)} | {v['servo_nm']:.2f} | {q['collapse_max_nm']:.2f} | {q['falls_p95_nm']:.2f} | {q['falls_max_nm']:.2f} | "
                    f"{_f(q.get('ratio_collapse'))} · {_f(q.get('ratio_p95'))} · {_f(q.get('ratio_max'))} | "
                    f"{_f(q.get('deflect_collapse_mm'))} · {_f(q.get('deflect_p95_mm'))} / {gap} | {_verdict(k, q)} |")
    T["loads"] = "\n".join(rows)
    sh = L["stops"].get("l_shoulder_shelf:lo", {}).get("judge", {})
    if sh:
        T["shelf_vert"] = (f"선반 끝 위아래 처짐(마찰 {P.shoulder_shelf.mu[0]:g}~{P.shoulder_shelf.mu[1]:g}): 무너짐 {sh['vert_collapse_mm']:.2f} · 넘어짐 95% "
                           f"{sh['vert_p95_mm']:.2f} · 최대 {sh['vert_max_mm']:.2f} mm / 어깨 피치 서보 밑 틈 {sh['vert_gap_mm']:g} mm")
    # 4. 다시 풀기 전 → 1차 → 2차 → 마지막(판정 모델 응력 비: 무너짐·95%·최대)
    hist = [("다시 풀기 전", R.get("loads_before")), ("1차", R.get("loads_r1")), ("2차", R.get("loads_r2")), ("3차", R.get("loads_r3")), ("마지막(4차)", L)]
    rows = ["| 정지턱 | " + " | ".join(n for n, x in hist if x) + " |", "| --- |" + " --- |" * sum(1 for n, x in hist if x)]
    for k in L["stops"]:
        cells = []
        for n, x in hist:
            if not x:
                continue
            q = (x["stops"].get(k) or {}).get("judge")
            if q is None and k == "l_shoulder_shelf:lo":
                q = (x["stops"].get("l_shoulder_roll:lo") or {}).get("judge") if n == "다시 풀기 전" else None
            if q is None or (k == "l_shoulder_roll:lo" and n == "다시 풀기 전"):
                cells.append("–")
            elif "ratio_collapse" not in q:
                cells.append("정지턱 상자 없음")
            else:
                bad = "" if q.get("ok") else " ✗"
                cells.append(f"{q['ratio_collapse']:.2f} · {q['ratio_p95']:.2f} · {q['ratio_max']:.2f}{bad}")
        rows.append(f"| {stop_ko(k)} | " + " | ".join(cells) + " |")
    n_over = [f"{n} {len(x['over'])}곳" for n, x in hist if x]
    T["history"] = "\n".join(rows) + "\n\n- 넘는 정지턱 수: " + ", ".join(n_over)
    # 5. 참고 모델 하중·참고 열
    rows = ["| 정지턱 | v1.14 구속 | 기본 접촉(20 ms) | 스프링 토크 꼭대기 N·m | 닿는 순간 속도 rad/s | 넘침 최대 | 그때 서보 틈 mm |", "| --- | --- | --- | --- | --- | --- | --- |"]
    for k, v in L["stops"].items():
        c, d, q = v.get("constraint") or {}, v.get("default") or {}, v["judge"]
        tr = lambda x: f"{x.get('collapse_max_nm', 0):.2f} · {x.get('falls_p95_nm', 0):.2f} · {x.get('falls_max_nm', 0):.2f}" if x else "–"
        rows.append(f"| {stop_ko(k)} | {tr(c)} | {tr(d)} | {q.get('peak_nm', 0):.1f} | {q.get('v_hit', 0):.1f} | {q.get('over_deg', 0):.2f}° | {_f(q.get('gap_at_max_mm'))} |")
    T["ref"] = "\n".join(rows)
    # 6. 가드
    g = L["guard"]["judge"]
    by = g["by"]
    rows = ["| 가드가 받는 힘(10 ms 평균, N) | 무너짐 최대 | 넘어짐 95% | 넘어짐 최대 | 계산 응력 비(무너짐·95%·최대) | 판정 |", "| --- | --- | --- | --- | --- | --- |"]
    fl, pr, sv = by["floor"], by["print"], by["servo"]
    rf = [fl[f"calc_{n}"]["ratio"] for n in ("collapse_max", "falls_p95", "falls_max")]
    rp = [pr[f"calc_{n}"]["ratio"] for n in ("collapse_max", "falls_p95", "falls_max")]
    rm = L["ratio_max"]
    ok = lambda r: r[0] <= rm["collapse_max"] and r[1] <= rm["falls_p95"] and r[2] <= rm["falls_max"]
    rows.append(f"| 바닥(아래 뒤 덩어리·뒤판) | {fl['collapse_max_n']:.0f} | {fl['falls_p95_n']:.0f} | {fl['falls_max_n']:.0f} | {rf[0]:.2f} · {rf[1]:.2f} · {rf[2]:.2f} "
                f"(뒤판 처짐 {fl['calc_falls_max']['deflect_mm']:.2f} mm < 틈 {fl['calc_falls_max']['back_gap_mm']:g}) | {'✓' if ok(rf) else '✗'} |")
    rows.append(f"| 출력물(날개·아래팔 등) | {pr['collapse_max_n']:.0f} | {pr['falls_p95_n']:.0f} | {pr['falls_max_n']:.0f} | {rp[0]:.2f} · {rp[1]:.2f} · {rp[2]:.2f} | "
                f"{'✓' if ok(rp) else '**알려진 예외' + (', 큰 초과**' if rp[2] > 2.0 or rp[1] > 1.5 or rp[0] > 1.5 else '**')} |")
    rows.append(f"| 서보 몸체(닿으면 안 되는 것) | {sv['collapse_max_n']:.0f} | {sv['falls_p95_n']:.0f} | {sv['falls_max_n']:.0f} | 표만(판정 ②는 무너짐 20번) | 무너짐 0 ✓ |")
    if by.get("cross"):
        cr = by["cross"]
        rows.append(f"| 반대쪽 다리 롤 링크(두 다리 사이 막이·옆판·뒤 덩어리끼리) | {cr['collapse_max_n']:.0f} | {cr['falls_p95_n']:.0f} | {cr['falls_max_n']:.0f} | "
                    f"표만(판 두께 방향 누름 — 서보 옆면이 받침) | – |")
    rows.append(f"| 합 | {g['collapse_max_n']:.0f} | {g['falls_p95_n']:.0f} | {g['falls_max_n']:.0f} | | |")
    st = g["servo_touch"]
    T["guard"] = "\n".join(rows) + (f"\n\n- 가드에 서보 몸체가 닿은 넘어짐: {st['falls_n']}/{st['falls_total']}번(가장 깊은 겹침 {st['max_pen_mm']:.2f} mm). 쌍: "
                                    + ", ".join(f"{k} {v}번" for k, v in sorted(st["pairs"].items(), key=lambda kv: -kv[1])[:6]))
    # 7. 서보 몸체가 받는 접촉 힘
    rows = ["| 서보 | 무너짐 최대 N | 넘어짐 95% N | 넘어짐 최대 N | 가장 큰 넘어짐 |", "| --- | --- | --- | --- | --- |"]
    for nm, v in sorted(L["servo"].items(), key=lambda kv: -kv[1].get("judge", {}).get("falls_max_n", 0)):
        q = v.get("judge") or {}
        at = q.get("falls_max_at") or {}
        rows.append(f"| {SERVO_KO.get(nm, nm)} | {q.get('collapse_max_n', 0):.1f} | {q.get('falls_p95_n', 0):.1f} | {q.get('falls_max_n', 0):.1f} | "
                    f"{at.get('dir', '–')} {at.get('group', '')} |")
    T["servo"] = "\n".join(rows)
    # 8. 넘어짐 화면 판정
    GK = (("main40", "앞·뒤·옆 40"), ("extra160", "다른 씨앗 160"), ("zero48", "고개 정면 48"), ("center96", "정면 근처 숙인 고개 96"))
    rows = ["| 모델 | " + " | ".join(n for _, n in GK) + " |", "| --- |" + " --- |" * len(GK)]
    for key, mdl in (("falls", "3.6"), ("falls_judge", "judge"), ("falls_constraint", "constraint"), ("falls_default", "default")):
        f = R.get(key)
        if not f:
            continue
        cells = [f"{f['groups'][gk]['screen_first']}·{f['groups'][gk]['screen_first_spec']} (넘어짐 {f['groups'][gk]['fell']}/{f['groups'][gk]['n']})" for gk, _ in GK]
        b = "**" if mdl in ("3.6", "judge") else ""
        rows.append(f"| {b}{MODEL_KO[mdl]}{b} | " + " | ".join(cells) + " |")
    T["falls"] = "\n".join(rows)
    if write:
        TABLES.write_text("\n\n".join(f"## {k}\n\n{v}" for k, v in T.items()) + "\n", encoding="utf-8")
    return T


def write():
    P = load()
    R = json.loads(OUT.read_text(encoding="utf-8"))
    info = fig_protect(P, R)
    R["fig_protect"] = info
    OUT.write_text(json.dumps(R, ensure_ascii=False, indent=1), encoding="utf-8")
    print(info)


if __name__ == "__main__":
    if sys.argv[1:] == ["guard"]:                                  # python -m sim.stage3.stage37_report guard
        print(fig_guard(load()))
    elif sys.argv[1:2] == ["front-ref"]:                           # python -m sim.stage3.stage37_report front-ref 기준 params 경로
        print(front_reference(sys.argv[2]))
    elif sys.argv[1:] == ["front"]:                                # python -m sim.stage3.stage37_report front → 정면 기준 표·그림
        P_ = load()
        R_ = json.loads(OUT.read_text(encoding="utf-8"))
        R_["front"] = fig_front(P_)
        OUT.write_text(json.dumps(R_, ensure_ascii=False, indent=1), encoding="utf-8")
        for v_, e_ in R_["front"].items():
            print(v_, e_["n_places"], "곳", e_["total_mm2"], "mm²", [(r_["area_mm2"], r_["outline_mm2"]) for r_ in e_["places"][:10]])
    elif sys.argv[1:] == ["tables"]:                               # python -m sim.stage3.stage37_report tables → out/reports/stage37_tables.md
        for k_, v_ in tables().items():
            print(f"## {k_}\n\n{v_}\n")
    elif sys.argv[1:] == ["legs-guard"]:                           # python -m sim.stage3.stage37_report legs-guard → legs_guard.png
        print(fig_legs_guard(load()))
    elif sys.argv[1:] == ["stops"]:                                # python -m sim.stage3.stage37_report stops → stops_v015.png
        print(fig_stops(load()))
    else:
        write()
