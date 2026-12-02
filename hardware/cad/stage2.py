"""단계 2 산출물: 부품 CAD(STEP·STL), 렌더, MJCF, 관절 범위 간섭, CAD 정밀 간섭, 출력 검사, 질량, OpenCR 배치 비교.

    python -m cad.stage2              # 전부(약 10~20분: CAD 정밀 간섭이 가장 오래 걸림)
    python -m cad.stage2 --quick      # CAD 정밀 간섭·벽 두께를 빼고(약 2분)

산출: out/stage2/(stl, step, renders), sim/mjcf/robot_stage2.xml, docs/reports/stage2/*.png,
docs/reports/stage2_checks.md, out/reports/stage2.json
"""
from __future__ import annotations

import argparse
import json
import math
import tempfile
import time
from pathlib import Path

import mujoco
import numpy as np
import yaml

from cad import ROOT, figures, render
from cad import checks2 as ck
from cad.assemblies import robot as rb
from cad.params import load
from cad.units import MM3_PER_CM3

OUT = ROOT / "out" / "stage2"
FIG = ROOT / "docs" / "reports" / "stage2"
COLOR = {
    "bracket": (0.80, 0.81, 0.84, 1.0), "shell": (0.36, 0.37, 0.41, 1.0), "foot": (0.36, 0.37, 0.41, 1.0),
    "hand": (0.36, 0.37, 0.41, 1.0), "head": (0.36, 0.37, 0.41, 1.0), "servo": (0.13, 0.13, 0.15, 1.0),
    "phone": (0.05, 0.05, 0.07, 1.0), "battery": (0.92, 0.55, 0.15, 1.0), "pcb": (0.15, 0.55, 0.32, 1.0),
    "pad": (0.20, 0.20, 0.20, 1.0), "magnet": (0.65, 0.66, 0.70, 1.0),
}


def _log(t0, msg):
    print(f"[{time.time() - t0:7.1f}s] {msg}", flush=True)


# ------------------------------------------------------------------ 렌더
def items(parts, loc_of=None):
    out = []
    for p in parts:
        s = p.solid
        if s is None:
            continue
        if loc_of:
            s = loc_of(p) * s
        out.append(render.Item(p.name, s, COLOR.get(p.kind, COLOR["bracket"])))
    return out


def views(parts, prefix, ppm, bounds=None, names=("front", "side", "top", "iso"), loc_of=None):
    its = items(parts, loc_of)
    panels = []
    titles = {"front": "정면", "side": "옆(왼쪽)", "top": "위", "iso": "등각", "back": "뒤"}
    vr = dict(render.VIEWS_ROBOT)
    vr["back"] = ((-1, 0, 0), (0, 0, 1))
    for v in names:
        d, up = vr[v]
        img, info = render.render_view(its, d, up, ppm=None if v == "iso" else ppm, px=1100, bounds=bounds)
        render.save_png(img, OUT / "renders" / f"{prefix}_{v}.png")
        panels.append((img, titles[v], None if v == "iso" else info["px_per_mm"]))
    return panels


def pose_location(A, angles: dict):
    """관절 각도(deg) → 부품별 Location(영점 자세 형상에 곱한다)."""
    links = A["links"]
    locs = {}
    from build123d import Location

    def link_loc(name):
        if name in locs:
            return locs[name]
        L = links[name]
        if L.parent is None:
            loc = Location()
        else:
            loc = link_loc(L.parent) * ck.joint_location(L, angles.get(L.joint, 0.0))
        locs[name] = loc
        return loc
    return lambda p: link_loc(p.link)


# ------------------------------------------------------------------ MJCF·훑기
def mjcf(P, A):
    from sim.scripts import gen_mjcf2 as g2
    xml = g2.to_xml(P, A["links"], A["parts"], A["masses"])
    path = ROOT / "software" / "sim" / "mjcf" / "robot_stage2.xml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(xml, encoding="utf-8")
    return xml, path


def sweeps(P, xml):
    from sim.scripts import sweep2
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    zero = sorted(sweep2.contacts(m, d))
    rows = sweep2.sweep(m, step=P.sweep.step_deg, margin=P.stage2_checks.stop_margin)
    ctx = []
    for joint, base in P.sweep.contexts.items():
        ctx += sweep2.sweep(m, joints=[joint], base=dict(base), step=P.sweep.step_deg, margin=P.stage2_checks.stop_margin)
    return m, zero, rows, ctx


def knee_table(P, m):
    """고관절 피치(앞으로 굽힘)별 무릎 최대 각도(같은 다리 안 접촉 전)."""
    from sim.scripts import sweep2
    out = []
    for side in ("l", "r"):
        for hp in P.stage2_checks.knee_hip_pitch:
            r = sweep2.sweep(m, joints=[f"{side}_knee"], base={f"{side}_hip_pitch": hp}, step=P.sweep.step_deg, margin=0.0)
            hit = [x for x in r if x["dir"] == "+"][0]["hit"]
            out.append({"side": side, "hip_pitch": hp, "knee_max": hit})
    return out


def pose_contacts(P, m, poses):
    from sim.scripts import sweep2
    d = mujoco.MjData(m)
    out = {}
    for name, ang in poses.items():
        sweep2.set_pose(m, d, ang)
        out[name] = sorted(sweep2.contacts(m, d))
    return out


# ------------------------------------------------------------------ OpenCR 배치 비교
def placement_compare(P, t0):
    """가로(105 = 좌우) vs 세로(75 = 좌우) — 같은 고관절 구조로 키 한도(435) 안에서 고관절 롤 바깥 범위."""
    from sim.scripts import gen_mjcf2 as g2, sweep2
    raw = yaml.safe_load(P.file.read_text(encoding="utf-8"))
    sw = P.servo.body[0]
    tp, fr, c = P.torso_parts, P.frame, P.torso.controller
    res = {}
    A0 = rb.assembly(P, regions=("leg", "arm", "neck", "torso"))
    F0 = A0["frames"]
    h_now = rb.frames(P)
    from cad.parts import head as head_mod
    total_now = head_mod.extent(P, F0, A0["mounts"])["top"] - F0["sole"]
    for name in ("horizontal", "vertical"):
        if name == "horizontal":
            width = c.size[0] + 2 * (fr.gap_static + tp.shell)
            height = P.torso.size[2]
        else:
            yaw_half = P.leg.hip_spacing / 2 + P.servo.geometry.axis_to_top
            width = max(P.refs_mm.torso[0], c.size[1] + 2 * (fr.gap_static + tp.shell), 2 * (yaw_half + fr.gap_static + tp.shell))
            height = c.size[0] + 2 * (fr.gap_static + tp.floor + tp.floor_gap)
        dh = height - P.torso.size[2]
        S = P.leg.pelvis_to_hip_pitch
        total = total_now + dh
        S_fit = S - max(total - P.refs_mm.height_allow[1], 0.0)
        raw2 = json.loads(json.dumps(raw))
        raw2["leg"]["pelvis_to_hip_pitch"] = S_fit
        with tempfile.TemporaryDirectory() as tmp:
            pth = Path(tmp) / "robot.yaml"
            pth.write_text(yaml.safe_dump(raw2, allow_unicode=True, sort_keys=False), encoding="utf-8")
            P2 = load(pth)
            A = rb.assembly(P2, regions=("leg",))
            m = mujoco.MjModel.from_xml_string(g2.to_xml(P2, A["links"], A["parts"], A["masses"]))
            rows = sweep2.sweep(m, joints=["l_hip_roll"], step=P.sweep.step_deg, margin=0.0)
        out_row = [r for r in rows if r["dir"] == "+"][0]
        res[name] = {"torso_w": width, "torso_h": height, "shoulder_w": P.arm.shoulder_outer_width,
                     "S": S_fit, "total": min(total, P.refs_mm.height_allow[1]) if S_fit < S else total,
                     "total_same_S": total, "roll_out": out_row["hit"] if out_row["hit"] is not None else out_row["end"],
                     "roll_hit": [p[2:] for p in out_row["pairs"]][:2]}
        _log(t0, f"배치 비교 {name}: 폭 {width:.1f}, 높이 {height:.1f}, S {S_fit:.1f} → 롤 바깥 {res[name]['roll_out']}")
    return res


# ------------------------------------------------------------------ 출력 검사
def print_checks(P, parts, full: bool, t0):
    pc = P.stage2_checks
    rows = []
    for p in parts:
        if not p.printed or p.name.startswith("r_"):
            continue
        s = ck.on_bed(p.solid, p.print_up)
        bb = s.bounding_box()
        bed = P.print.bed
        dims = sorted((bb.size.X, bb.size.Y))
        fits = dims[1] <= max(bed[0], bed[1]) and dims[0] <= min(bed[0], bed[1]) and bb.size.Z <= bed[2]
        ov = ck.overhangs(s, P.print.overhang_deg, pc.small_hole_r, pc.bed_tol)
        ov_area = sum(a for a, w, z in ov)
        low = float(getattr(p, "support_under", 0.0) or 0.0)                 # 이 높이 아래에서 시작하는 오버행은 서포트(굴림 발판의 굽은 아랫면)
        big = [o for o in ov if o[1] > P.print.max_bridge or (low and o[2] <= low)]
        bridges = [o for o in ov if o not in big]
        row = {"name": p.name, "up": p.print_up, "size": (bb.size.X, bb.size.Y, bb.size.Z), "fits": fits,
               "overhang_mm2": ov_area, "bridge_mm2": sum(o[0] for o in bridges), "support_mm2": sum(o[0] for o in big),
               "support_w": max((o[1] for o in big), default=0.0), "kind": p.kind, "note": p.note}
        if full:
            th = ck.thickness(p.solid, pc.mesh_tol, pc.rays, pc.seed)
            rule = {"bracket": P.print.min_wall_servo_mount, "foot": P.print.min_wall_structural}.get(p.kind, P.print.min_wall_shell)
            row.update({"t_min": float(th.min()), "t_p01": float(np.percentile(th, 1)), "t_rule": rule,
                        "t_below": float((th < rule - pc.thick_tol).mean())})
        rows.append(row)
        _log(t0, f"출력 검사 {p.name}")
    return rows


def export(P, parts, t0):
    from build123d import export_step
    stl = OUT / "stl"
    step = OUT / "step"
    stl.mkdir(parents=True, exist_ok=True)
    step.mkdir(parents=True, exist_ok=True)
    for p in parts:
        if not p.printed:
            continue
        s = ck.on_bed(p.solid, p.print_up)
        V, F = render.tessellate(s, P.stage2_checks.mesh_tol, P.stage2_checks.mesh_ang)
        render.write_stl(stl / f"{p.name}.stl", V, F)
        export_step(p.solid, str(step / f"{p.name}.step"))
    _log(t0, f"STL·STEP {sum(1 for p in parts if p.printed)}개")


# ------------------------------------------------------------------ 질량·치수
def mass_table(P, A):
    groups = {}
    for p in A["parts"]:
        m = A["masses"].get(p.name, 0.0)
        if p.kind == "servo":
            g = "servos"
        elif p.kind == "phone":
            g = "phone"
        elif p.kind in ("battery",):
            g = "battery"
        elif p.kind in ("pcb",):
            g = "electronics"
        elif p.link in ("head",) and p.printed:
            g = "head_prints"
        elif p.kind == "magnet":
            g = "head_prints"
        elif p.printed:
            g = "prints"
        else:
            g = "other"
        groups[g] = groups.get(g, 0.0) + m
    e = P.mass_split_g.electronics
    groups["cables_limbs"] = 2 * (e.cables_leg + e.cables_arm)
    groups["electronics"] = groups.get("electronics", 0.0) + groups.pop("other", 0.0)
    return groups


def com(A):
    m = mx = my = mz = 0.0
    for p in A["parts"]:
        w = A["masses"].get(p.name, 0.0)
        if not w or not p.add:
            continue
        c = np.mean([pr.center for pr in p.add], axis=0) if p.solid is None else np.array(tuple(p.solid.center()))
        m += w
        mx, my, mz = mx + w * c[0], my + w * c[1], mz + w * c[2]
    return (mx / m, my / m, mz / m)


def sizes(P, A):
    from cad.parts import head as head_mod, torso as torso_mod
    F = A["frames"]
    X = head_mod.extent(P, F, A["mounts"])
    T = torso_mod.layout(P, F)
    return {
        "height": X["top"] - F["sole"], "head": (X["L"], X["W"]),
        "torso": (T["xf"] - T["xb"], 2 * T["hw"], F["z_top"] - F["S"]),
        "shoulder_w": 2 * F["y_face"], "hip_pitch_h": -F["sole"], "crotch": F["S"] - F["sole"],
        "neck": X["bottom"] - F["z_top"], "thigh": -F["knee"], "shin": F["knee"] - F["ankle"],
        "ankle_h": F["ankle"] - F["sole"], "hip_dz": F["z_roll"], "arm_outer": 2 * (F["y_roll"] + P.arm.hand_width / 2),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="CAD 정밀 간섭·벽 두께 생략")
    args = ap.parse_args()
    t0 = time.time()
    P = load()
    OUT.mkdir(parents=True, exist_ok=True)
    FIG.mkdir(parents=True, exist_ok=True)
    A = rb.assembly(P, cad_mass=True)
    _log(t0, f"부품 {len(A['parts'])}개, 출력 부품 {sum(p.printed for p in A['parts'])}개")
    xml, xml_path = mjcf(P, A)
    m, zero, rows, ctx = sweeps(P, xml)
    _log(t0, f"MJCF·훑기: 영점 접촉 {len(zero)}")
    knees = knee_table(P, m)
    poses = {k: dict(v) for k, v in P.stage2_poses.items()}
    pc = pose_contacts(P, m, poses)
    cmp = placement_compare(P, t0)
    S = sizes(P, A)
    M = mass_table(P, A)
    C = com(A)
    pr = print_checks(P, A["parts"], not args.quick, t0)
    inter = None
    if not args.quick:
        cfgs = ck.configs(A["links"])
        inter = ck.interference(P, [p for p in A["parts"] if p.solid is not None], A["links"], cfgs,
                                P.stage2_checks.interference_mm3, log=lambda n: None)
        _log(t0, f"CAD 정밀 간섭 {len(cfgs)}자세: {len(inter)}건")
    export(P, A["parts"], t0)
    figs = render_all(P, A, t0)
    data = {"sizes": S, "mass": M, "com": C, "zero": zero, "rows": rows, "ctx": ctx, "knees": knees, "poses": pc,
            "compare": cmp, "print": pr, "inter": inter, "figs": figs, "quick": args.quick}
    write_checks(P, A, data)
    rep = ROOT / "out" / "reports"
    rep.mkdir(parents=True, exist_ok=True)

    def conv(o):
        if isinstance(o, (np.floating, np.integer, np.bool_)):
            return o.item()
        if isinstance(o, Path):
            return str(o.relative_to(ROOT))
        if isinstance(o, (set, tuple)):
            return list(o)
        raise TypeError(type(o))
    (rep / "stage2.json").write_text(json.dumps(data, default=conv, ensure_ascii=False, indent=1), encoding="utf-8")
    _log(t0, "끝")



def render_all(P, A, t0) -> dict:
    parts = [p for p in A["parts"] if p.solid is not None]
    figs = {}
    lo, hi = render_bounds(parts)
    span = max(hi[2] - lo[2], hi[1] - lo[1])
    ppm = P.stage2_render.px / span / (1 + 2 * P.stage2_render.margin)
    panels = views(parts, "robot", ppm, bounds=(lo, hi))
    figs["robot"] = figures.panel_sheet(panels, FIG / "robot.png", "단계 2 부품 CAD 전체(영점 자세)", ncols=len(panels))
    _log(t0, "렌더: 전체")
    # 왼쪽 다리
    leg = [p for p in parts if p.link.startswith("l_") and any(k in p.link for k in rb.LEG_LINKS)]
    panels = views(leg, "leg", None, names=("front", "side", "iso", "back"))
    figs["leg"] = figures.panel_sheet(panels, FIG / "leg.png", "왼쪽 다리(요 링크 ~ 발)", ncols=len(panels))
    # 팔
    arm = [p for p in parts if p.link.startswith("l_") and any(k in p.link for k in rb.ARM_LINKS)]
    panels = views(arm, "arm", None, names=("front", "side", "iso"))
    figs["arm"] = figures.panel_sheet(panels, FIG / "arm.png", "왼팔(어깨 브래킷 ~ 손)", ncols=len(panels))
    # 머리·목
    head = [p for p in parts if p.link in ("head", "neck")]
    panels = views(head, "head", None, names=("front", "side", "back", "iso"))
    figs["head"] = figures.panel_sheet(panels, FIG / "head.png", "머리(MagSafe 받침판·받침·뒤 덮개·틸트 브래킷·폰)와 목 브래킷",
                                       ncols=len(panels))
    # 몸통 속(앞 반쪽·윗덮개 빼고)
    body = [p for p in parts if p.link == "base_link" and p.name not in ("torso_front", "torso_top")]
    panels = views(body, "torso", None, names=("front", "top", "iso"))
    figs["torso"] = figures.panel_sheet(panels, FIG / "torso.png", "몸통 속(앞 반쪽·윗덮개를 뺌): OpenCR 가로, 배터리, 서보",
                                        ncols=len(panels))
    _log(t0, "렌더: 부위")
    # 자세
    pp = []
    for name in P.stage2_render.poses:
        ang = dict(P.stage2_poses[name])
        its = items(parts, pose_location(A, ang))
        d, up = render.VIEWS_ROBOT["iso"]
        img, info = render.render_view(its, d, up, px=P.stage2_render.pose_px)
        render.save_png(img, OUT / "renders" / f"pose_{name}.png")
        pp.append((img, name, None))
    figs["poses"] = figures.panel_sheet(pp, FIG / "poses.png", "자세 예(접촉 확인용)", ncols=len(pp))
    _log(t0, "렌더: 자세")
    return figs


def render_bounds(parts):
    lo = np.full(len(("x", "y", "z")), np.inf)
    hi = -lo
    for p in parts:
        bb = p.solid.bounding_box()
        lo = np.minimum(lo, (bb.min.X, bb.min.Y, bb.min.Z))
        hi = np.maximum(hi, (bb.max.X, bb.max.Y, bb.max.Z))
    return tuple(lo), tuple(hi)


# ------------------------------------------------------------------ 보고서 표
def _ang(a):
    return "—" if a is None else f"{a:+.0f}°"


def _cls(pairs):
    from sim.scripts import sweep2
    return "·".join(sorted({sweep2.classify(p) for p in pairs})) if pairs else ""


CLS_KR = {"same": "같은 사슬", "torso": "몸통·머리", "other": "다리끼리", "arm": "팔이 닿음"}


def write_checks(P, A, data):
    S, M, C = data["sizes"], data["mass"], data["com"]
    ref = P.refs_mm
    L = []
    w = L.append
    w("# 단계 2 검사 결과(자동 생성)")
    w("")
    w(f"`python -m cad.stage2{' --quick' if data['quick'] else ''}`가 만든 표다. 손으로 고치지 않는다. 설명은 [stage2.md](stage2.md).")
    w("")
    w("## 1. 크기")
    w("")
    w("| 항목 | 값(mm) | 기준 | 차이 |")
    w("| --- | --- | --- | --- |")
    w(f"| 키(발바닥 ~ 머리 끝) | {S['height']:.1f} | 허용 {ref.height_allow[0]}~{ref.height_allow[1]} | "
      f"{'안' if ref.height_allow[0] <= S['height'] <= ref.height_allow[1] else '밖'} |")
    w(f"| 머리 폭 × 높이(1호기 폰 케이스 어림) | {S['head'][0]:.1f} × {S['head'][1]:.1f} | 대상 폰 {P.phone.envelope_min[0]}~{P.phone.envelope_max[0]} × "
      f"{P.phone.envelope_min[1]}~{P.phone.envelope_max[1]} | — |")
    w(f"| 몸통 깊이 × 폭 × 높이 | {S['torso'][0]:.1f} × {S['torso'][1]:.1f} × {S['torso'][2]:.1f} | 최대 "
      f"{P.torso.size_max[1]} × {P.torso.size_max[0]} × {P.torso.size_max[2]} | |")
    w(f"| 어깨 바깥 폭(피치 출력면 사이) | {S['shoulder_w']:.1f} | {P.arm.shoulder_outer_width}(187까지) | |")
    w(f"| 팔 바깥 끝 사이 | {S['arm_outer']:.1f} | 그림 약 258 | |")
    w(f"| 고관절 피치 축 높이 | {S['hip_pitch_h']:.1f} | 그림 {ref.hip_pitch_height} | {100 * (S['hip_pitch_h'] / ref.hip_pitch_height - 1):+.1f}% |")
    w(f"| 골반 아랫면(요 혼 면) 높이 | {S['crotch']:.1f} | 그림 가랑이 {ref.crotch_to_sole} | |")
    w(f"| 허벅지 · 정강이 · 발목 높이 | {S['thigh']:.0f} · {S['shin']:.0f} · {S['ankle_h']:.0f} | 시작값 70 · 70 · 35 | |")
    w(f"| 고관절 롤 축 − 피치 축 높이 | {S['hip_dz']:.1f} | 교차 목표 0 | |")
    w(f"| 목(몸통 윗면 ~ 머리 아랫면) | {S['neck']:.1f} | {P.neck.height} | |")
    w("")
    w("## 2. OpenCR 배치 비교(같은 고관절 구조, 키 435 안)")
    w("")
    w("| 배치 | 몸통 폭 | 몸통 높이 | 골반 아래(요 혼 ~ 피치 축) | 키 | 고관절 롤 바깥 최대 | 막는 것 |")
    w("| --- | --- | --- | --- | --- | --- | --- |")
    for k, r in data["compare"].items():
        kr = {"horizontal": "가로(105 = 좌우)", "vertical": "세로(75 = 좌우)"}[k]
        hit = ", ".join(f"{a}–{b}" for a, b in r["roll_hit"]) or "범위 끝까지 안 닿음"
        w(f"| {kr} | {r['torso_w']:.1f} | {r['torso_h']:.1f} | {r['S']:.1f} | {r['total']:.1f} | {r['roll_out']:.0f}° | {hit} |")
    w("")
    w("## 3. 관절 범위 간섭(부품 기본 형상, 다른 관절 0°)")
    w("")
    w(f"범위 끝 너머 {P.stage2_checks.stop_margin}°(기구 정지턱 자리)까지 돌려 처음 닿는 각도. 영점 자세 접촉: "
      f"{'없음' if not data['zero'] else len(data['zero'])}.")
    w("")
    w("| 관절 | 방향 | 범위 끝 | 처음 닿음 | 범위 안? | 무엇과 | 구분 |")
    w("| --- | --- | --- | --- | --- | --- | --- |")
    for r in data["rows"]:
        what = ", ".join(sorted({f"{p[2]}–{p[3]}" for p in r["pairs"]}))[:80]
        cls = _cls(r["pairs"])
        w(f"| {r['joint']} | {r['dir']} | {r['end']:+.0f}° | {_ang(r['hit'])} | {'예' if r['in_range'] else ''} | {what} | "
          f"{'·'.join(CLS_KR[c] for c in cls.split('·')) if cls else ''} |")
    for r in data["ctx"]:
        what = ", ".join(sorted({f"{p[2]}–{p[3]}" for p in r["pairs"]}))[:80]
        cls = _cls(r["pairs"])
        w(f"| {r['joint']} (맥락 {r['base']}) | {r['dir']} | {r['end']:+.0f}° | {_ang(r['hit'])} | {'예' if r['in_range'] else ''} | "
          f"{what} | {'·'.join(CLS_KR[c] for c in cls.split('·')) if cls else ''} |")
    w("")
    w("## 4. 무릎 최대 각도와 고관절 피치")
    w("")
    w("| 다리 | 고관절 피치 | 무릎 최대(같은 다리 안 접촉 전) |")
    w("| --- | --- | --- |")
    for k in data["knees"]:
        w(f"| {k['side']} | {k['hip_pitch']:+.0f}° | {_ang(k['knee_max']) if k['knee_max'] is not None else '120° 이상'} |")
    w("")
    w("## 5. 자세별 접촉")
    w("")
    w("| 자세 | 접촉 |")
    w("| --- | --- |")
    for k, v in data["poses"].items():
        txt = ", ".join(sorted({f"{p[2]}–{p[3]}" for p in v})) or "없음"
        w(f"| {k} | {txt} |")
    w("")
    if data["inter"] is not None:
        w("## 6. CAD 정밀 간섭(영점 + 관절마다 범위 양 끝)")
        w("")
        from sim.scripts import sweep2
        link_of = {p.name: p.link for p in A["parts"]}
        if not data["inter"]:
            w(f"겹친 부피 {P.stage2_checks.interference_mm3} mm³ 넘는 쌍 없음.")
        else:
            w(f"겹친 부피 {P.stage2_checks.interference_mm3} mm³ 넘는 쌍. 영점 자세: "
              f"{'없음' if not [x for x in data['inter'] if x[0] == 'zero'] else '있음'}.")
            w("")
            w("| 자세 | 부품 | 부품 | 겹친 부피(mm³) | 구분 |")
            w("| --- | --- | --- | --- | --- |")
            for n, a, b, v in data["inter"]:
                c = sweep2.classify((link_of[a], link_of[b]))
                w(f"| {n} | {a} | {b} | {v:.1f} | {CLS_KR[c]} |")
        w("")
    w("## 7. 출력 검사(왼쪽·가운데 부품, 오른쪽은 거울상)")
    w("")
    w(f"베드 {P.print.bed[0]} × {P.print.bed[1]} × {P.print.bed[2]}. 오버행 = 수평에서 {P.print.overhang_deg}° 넘게 누운 아랫면(베드 면 제외). "
      f"짧은 폭 {P.print.max_bridge} mm 이하는 다리 놓기로, 그보다 넓으면 서포트 필요로 센다.")
    w("")
    w("| 부품 | 출력 방향(위) | 크기 | 베드 | 벽 두께 최소 / 하위 1% (기준) | 다리 놓기 mm² | 서포트 mm²(폭) |")
    w("| --- | --- | --- | --- | --- | --- | --- |")
    for r in data["print"]:
        sz = " × ".join(f"{v:.0f}" for v in r["size"])
        th = (f"{r['t_min']:.2f} / {r['t_p01']:.2f} ({r['t_rule']})" if "t_min" in r else "—")
        sup = f"{r['support_mm2']:.0f} ({r['support_w']:.0f})" if r["support_mm2"] else "0"
        w(f"| {r['name']} | {r['up']} | {sz} | {'통과' if r['fits'] else '넘침'} | {th} | {r['bridge_mm2']:.0f} | {sup} |")
    w("")
    w("## 8. 질량(g)")
    w("")
    tot = sum(M.values())
    b = P.mass_budget_g
    w("| 묶음 | 추정 | 예산 |")
    w("| --- | --- | --- |")
    w(f"| 서보 20 | {M.get('servos', 0):.0f} | {b.servos} |")
    w(f"| 머리(폰·케이스 상한 + 받침·덮개·틸트 브래킷·링 모듈) | {M.get('phone', 0) + M.get('head_prints', 0):.0f} | {b.head} |")
    w(f"| 배터리 | {M.get('battery', 0):.0f} | {b.battery} |")
    w(f"| 전장·배선(OpenCR, XIAO·허브, 몸통·팔다리 배선) | {M.get('electronics', 0) + M.get('cables_limbs', 0):.0f} | {b.electronics_cables} |")
    w(f"| 나머지 출력물 | {M.get('prints', 0):.0f} | {b.other_prints} |")
    w(f"| 합 | {tot:.0f} | 상한 {b.total_max} |")
    w("")
    w(f"무게중심(영점 자세, base 기준): x {C[0]:+.1f}, y {C[1]:+.1f}, z {C[2]:+.1f} mm. 출력 부품은 CAD 부피 × PLA "
      f"{P.print.density} g/cm³ × 채움 비율(print.fill).")
    w("")
    w("## 9. 파일")
    w("")
    w("- 출력용 STL(출력 방향, 베드 위): `out/stage2/stl/*.stl` · 조립 위치 STEP: `out/stage2/step/*.step` (다시 만들면 생김)")
    w("- MJCF(부품 기본 형상 충돌, 질량): `sim/mjcf/robot_stage2.xml`")
    w("- 그림: " + ", ".join(f"[{k}](stage2/{Path(v).name})" for k, v in data["figs"].items()))
    (ROOT / "docs" / "reports" / "stage2_checks.md").write_text("\n".join(L) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
