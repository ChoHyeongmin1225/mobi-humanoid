"""판정 모델(SPEC v1.14 10장, params safety.judge_model): 토크 끈 무너짐 ②·정지턱·가드 하중·서보 몸체 접촉 힘을 내는 MuJoCo 모델.

- 부품 기본 형상끼리·바닥이 닿는다(recheck36._shutdown_model: 영점에서 겹친 몸체 쌍·부모–자식은 뺀다). 넘어짐도 같은 모델
  (judge_model.falls_self_contact — 바닥만 닿으면 팔이 몸통을 지나 정지턱이 하중을 다 받는다).
- 관절 한계 → 방향마다 고정 힘줄 한계 'lim__관절__lo|hi'(관절 한계는 끔). 자리 = stops34 정지 각(CAD에서 처음 닿는 각),
  시간 상수 = 처짐 맞춤: 정지턱 K = 설계 하중 × 닿는 반지름 ÷ 처짐(stops34 표, N·m/rad)과 MuJoCo 한계 구속의 정적 강성
  K = 1 ÷ ((1 − d) · Â · tc²)(Â = 힘줄 invweight0 = 관절 1 ÷ I_eff, 서보 armature 포함)에서 tc = √(1 ÷ ((1 − d) Â K)).
  solimp는 d0 = dmax = 0.95(작은 처짐에서도 d가 같아 정적 강성이 K 그대로). 가장 단단한 값 tc_min_ms(2 ms = 물리 1 ms의 2배).
- 정지턱 역할 출력물 접촉(가드·발목 묶음 날개): geom 우선순위 1 + solref·solimp(그 geom이 끼는 접촉은 이 값). 접촉점 하나의
  정적 강성도 같은 식(Â = 두 몸체 body_invweight0 병진의 합 — MuJoCo 근사, scratchpad 시험으로 확인: 상자–바닥 접촉점 4개 =
  4 × 공식). K는 가드 처짐 계산(guard_k: 닫힌 상자 단면 + 계단 판 외팔 + 날개 누름)의 설계 힘 ÷ 처짐, 접촉점 n_contact개로 나눈다.
- 다른 몸체 쌍인 관절 정지턱(어깨 피치 막이 ↔ 위팔)은 그 정지턱 상자 접촉을 끈다 — 힘줄 한계가 정지턱이다(두 번 세지 않게).
- v0.15(SPEC v1.15): 관절 정지턱은 정지 각 밖에서만 듣는 스프링(죽은 구간 힘줄 'sp__관절__lo|hi', 토크 = −K × 넘은 각, 감쇠 0) — 구속은 부딪히는 순간
  (1 − d)K인 임계 감쇠 스프링처럼 움직여 넘침이 크고(= 닿는 속도 × tc ÷ e, 무릎 시험으로 확인) 하중이 작게 나왔다. √(I_eff ÷ K) < tc_min인 단단한
  정지턱은 구속(tc_min)으로 둔다.
- mode: 'judge' 스프링(판정), 'constraint' v1.14 구속 모델(정적 강성 맞춤 — 참고), 'default' MuJoCo 기본(관절 한계 그대로 20 ms — 참고).

    python -m sim.stage3.judge table      # 정지턱마다 K·tc 표(out/reports/stage37_judge.json 'table')
"""
from __future__ import annotations

import json
import math
import re

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load

SIM_DIR = ROOT / "out" / "sim"
OUT = ROOT / "out" / "reports" / "stage37_judge.json"
BIG = 10.0                                     # 힘줄 한계 반대쪽(rad) — 한쪽만 닿게
SHELF_KEY = "l_shoulder_shelf:lo"              # 어깨 선반(정지턱 역할 접촉)의 표 이름 — 하중은 선반이 위팔에 주는 어깨 롤 축 토크
MIRROR_SWAP = ("hip_roll", "hip_yaw", "ankle_roll", "shoulder_roll", "elbow")   # x·z축 관절: 오른쪽은 각 부호와 lo/hi가 바뀐다


def solimp(P):
    d = float(P.stage3.judge.d)
    return (d, d, 0.001, 0.5, 2.0)


def tc_min(P) -> float:
    return float(P.safety.judge_model.tc_min_ms) / 1000.0


def tc_from_k(P, K, Ahat, scale=1.0) -> float:
    """정적 강성 K(N·m/rad 또는 N/m)를 내는 시간 상수(s): K = 1 ÷ ((1 − d) Â tc²). scale = 단단함 배수(0.5 = 처짐 2배)."""
    d = float(P.stage3.judge.d)
    if K is None or not math.isfinite(K) or K <= 0:
        return tc_min(P)
    return max(tc_min(P), math.sqrt(1.0 / ((1.0 - d) * Ahat * K * scale)))


# ---------------------------------------------------------------- 정지턱 표(stops34)
def stop_table(P, R=None) -> dict:
    """왼쪽·목 정지턱마다 {정지 각, 설계 하중 N·m, 닿는 반지름, 처짐(설계 하중에서), K, 비, 서보 틈, 닿는 쌍}.
    키 '관절:lo|hi'. 처짐 계산이 없으면(정지턱 상자 없이 원래 닿는 곳) K None."""
    from sim.scripts import stops34 as S
    R = R or S.check(P, knee_scan=False)
    out = {}
    for r in R["rows"]:
        if r.get("stop") is None or "stall_nmm" not in r:
            continue
        key = f"{r['joint']}:{'hi' if r['dir'] == '+' else 'lo'}"
        if r.get("label") == "shelf":                        # v0.15 어깨 선반: 관절 정지턱(힘줄)이 아니라 정지턱 역할 접촉 — 따로 적는다
            key = SHELF_KEY
        if key in out:                                       # 어깨 피치는 롤마다 줄이 여럿 — 응력 계산이 있는 첫 줄
            continue
        f = r.get("forces") or []
        rows = [x for ff in f for x in ff.get("rows", [])]
        has = any("stress_mpa" in x for x in rows)
        rad = float(f[0]["r_mm"]) if f else None
        dfl = max([x.get("deflect_mm", 0.0) or 0.0 for x in rows] or [0.0]) if has else None
        T = float(r["stall_nmm"]) / 1000.0
        ratio = max(S.worst_ratio(ff) for ff in f) if has else None
        K = None
        if has and rad:
            K = math.inf if dfl <= 1e-6 else T * rad / dfl
        out[key] = {"joint": r["joint"], "dir": r["dir"], "stop_deg": float(r["stop"]), "end_deg": float(r["end"]),
                    "design_nm": T, "r_mm": rad, "deflect_mm": dfl, "K_nm_rad": K, "ratio": ratio,
                    "servo_gap_mm": r.get("servo_gap")[0] if isinstance(r.get("servo_gap"), (list, tuple)) else r.get("servo_gap"),
                    "pairs": r.get("pairs"), "shape": (f[0]["rows"][0].get("type") if f and f[0].get("rows") else None)}
        if r.get("label"):
            out[key]["label"] = r["label"]
        if r.get("label") == "shelf":                        # 닿는 면 법선 단단함(N/m), 끝의 위아래 처짐(설계 하중에서)과 어깨 피치 서보 밑 틈
            vd = [x for x in rows if "vert_gap_mm" in x]
            F = float(f[0]["F_r_n"])
            out[key].update(contact=True, F_n=F, lever_mm=float(f[0].get("lever_mm") or rad),
                            K_n_m=math.inf if not dfl or dfl <= 1e-9 else F / (dfl / 1000.0),
                            vert_deflect_mm=max(x["vert_deflect_mm"] for x in vd) if vd else None,
                            vert_gap_mm=vd[0]["vert_gap_mm"] if vd else None, shape="몸통 옆 선반(평판)")
    return out


def mirror(key: str) -> list:
    """왼쪽 정지턱 키 → 모델 관절별 (관절, 방향, 각 부호): 왼쪽 그대로 + 오른쪽 거울. 목은 하나."""
    j, s = key.split(":")
    if not j.startswith("l_"):
        return [(j, s, 1.0)]
    base = j[2:]
    out = [(j, s, 1.0)]
    if base in MIRROR_SWAP:
        out.append(("r_" + base, "lo" if s == "hi" else "hi", -1.0))
    else:
        out.append(("r_" + base, s, 1.0))
    return out


# ---------------------------------------------------------------- 가드 처짐 계산
def guard_boxes(P, side="l") -> dict:
    """가드 상자(왼쪽 기준 base 좌표 mm): 롤 링크 'block'·'back'·계단 'steps_in'/'steps_out'·'ext', 발목 묶음 날개 'fins'."""
    g = P.hip_roll_guard
    rl = [np.array(b, float) for b in g.l_hip_roll_link]
    fins = [np.array(b, float) for b in g.l_ankle_link]
    n = (len(rl) - 2) // 2
    return {"block": rl[0], "back": rl[1], "steps_in": rl[2:2 + n - 1], "ext_in": rl[1 + n], "steps_out": rl[2 + n:1 + 2 * n],
            "ext_out": rl[1 + 2 * n], "fins": fins}


def guard_k(P, F=None, side_frac=None) -> dict:
    """가드 + 날개 처짐·응력 어림(설계 힘 F N이 계단 아래 끝에 걸릴 때 — 무너짐에서 날개 위 끝이 아래에서 민다).
    단단함(접촉 법선 = 롤 링크 좌표에서 거의 위, 판정 모델 기록): 계단 판 면 안 누름(높이 h, 폭 w = 날개 두께 + 2h, 45° 퍼짐)
    + 닫힌 상자 단면(원래 옆판 아래 끝 z_cut에서 가드 옆판·뒤판·피치 서보 U 뒤판) 굽힘·비틂 + 날개 면 안 누름 → K = F ÷ 처짐.
    세기: 닫힌 상자 σ·τ(층 안), 계단 판 옆 성분(side_frac × F, 판 두께 방향) 외팔 굽힘(층 사이 — 판이 세로, 층은 수평), 닿는 곳 누름
    (날개 두께 × 계단 판 두께, 두 옆판이 나눠 받음)."""
    J = P.stage3.judge
    F = float(F if F is not None else J.guard_design_n)
    fs_ = float(J.guard_side_frac if side_frac is None else side_frac)
    E = float(P.stop_check.pla_e_mpa)
    G = E / (2 * (1 + float(P.stop_check.pla_poisson)))
    B = guard_boxes(P)
    z_cut = float(B["ext_in"][0][2])                      # 계단 위 끝 = 원래 옆판 아래 끝
    x_front = float(J.guard_box_front_x)                  # 피치 서보 U 뒤판(롤 링크 앞벽) 바깥 x
    x0, x1 = float(B["back"][0][0]), x_front
    y0, y1 = float(B["block"][0][1]), float(B["block"][1][1])
    t_side = float(B["steps_in"][0][1][1] - B["steps_in"][0][0][1])
    t_back = float(B["back"][1][0] - B["back"][0][0])
    t_front = float(J.guard_box_front_t)
    skirt_len = float(B["steps_in"][-1][1][0] - B["steps_in"][0][0][0])
    W, D = y1 - y0, x1 - x0                               # 상자 단면 바깥 폭(y)·깊이(x)
    fin = B["fins"][0]
    t_fin, fin_w, fin_h = float(fin[1][0] - fin[0][0]), float(fin[1][1] - fin[0][1]), float(fin[1][2] - fin[0][2])
    Iy = 2 * t_side * D ** 3 / 12 + t_back * W * (D / 2) ** 2 + t_front * W * (D / 2) ** 2
    Ix = 2 * t_side * D * (W / 2 - t_side / 2) ** 2 + (t_back + t_front) * W ** 3 / 12
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    px, py = float(B["steps_in"][0][0][0]) + t_side, y0 + t_side / 2       # 닿는 점 = 안쪽 계단 뒤(상자 가운데에서 가장 먼 쪽)
    Mx, My = F * abs(py - cy), F * abs(px - cx)
    sig_box = Mx * (W / 2) / Ix + My * (D / 2) / Iy
    A_wall = 2 * t_side * D + (t_back + t_front) * W
    h = z_cut - float(B["block"][0][2])                   # 가드가 원래 옆판 아래로 내민 높이(가장 깊은 뒤)
    Jt = 4 * (D * W) ** 2 / (2 * D / t_side + W / t_back + W / t_front)     # 닫힌 단면 비틂(Bredt)
    T = F * abs(py - cy)
    tau_box = T / (2 * D * W * min(t_side, t_back, t_front)) + 1.5 * F / A_wall
    d_box = F * h ** 3 / (3 * E * min(Ix, Iy)) + F * h / (5.0 / 6.0 * G * A_wall) + T * h / (G * Jt) * abs(py - cy)
    w = min(skirt_len, t_fin + 2 * h)                     # 계단 판에서 힘이 퍼지는 폭(45°)
    d_comp = F * h / (E * t_side * w)                     # 한 옆판이 다 받는다고(보수)
    d_fin = F * fin_h / (E * t_fin * fin_w)
    defl = d_box + d_comp + d_fin
    fs = fs_ * F
    sig_step = 6 * fs * h / (w * t_side ** 2)             # 옆 성분 외팔 굽힘(층 사이)
    d_side = 4 * fs * h ** 3 / (E * w * t_side ** 3)      # 옆 처짐(참고 — 접촉 법선 단단함에는 넣지 않음)
    sig_bear = F / (t_fin * t_side)                       # 닿는 곳 누름(한 옆판, 보수)
    allow_in, allow_out = float(P.stop_check.allow_mpa.inlayer), float(P.stop_check.allow_mpa.interlayer)
    ratio = max(sig_box / allow_in, tau_box / allow_in, sig_step / allow_out, sig_bear / allow_in)
    return {"F_n": F, "z_cut": z_cut, "box_mm": [round(D, 2), round(W, 2)], "walls_mm": [t_side, t_back, t_front], "drop_mm": round(h, 2),
            "spread_w_mm": round(w, 2), "sigma_box_mpa": round(sig_box, 2), "tau_box_mpa": round(tau_box, 2), "sigma_step_mpa": round(sig_step, 2),
            "sigma_bear_mpa": round(sig_bear, 2), "ratio": round(ratio, 3), "side_frac": fs_,
            "deflect_mm": {"box": round(d_box, 5), "skirt": round(d_comp, 5), "fin": round(d_fin, 5), "sum": round(defl, 5), "side_ref": round(d_side, 4)},
            "K_n_m": F / (defl / 1000.0) if defl > 0 else math.inf}


def guard_floor(P, F) -> dict:
    """가드 아래 뒤 덩어리·뒤판이 바닥에 눌릴 때(SPEC v1.15 8장 고관절 — 뒤로·옆으로 넘어질 때 덩어리 아래 뒤 모서리가 바닥에 닿는다): 힘 F N이
    덩어리 뒤 모서리 선(폭 전체)에 고르게 걸린다고 본다. 덩어리는 두 옆판(계단 판 뒤 끝) 사이에 걸친 보 — 앞쪽(x) 굽힘이 약한 쪽.
    σ = (F·L ÷ 8)·c ÷ I(층 안 — 굽힘 응력이 폭 방향), 옆판은 면 안 전단, 처짐 = 5·F·L³ ÷ (384·E·I) + 옆판 전단 처짐 → 뒤판이 롤 서보 쪽으로 가는 거리.
    뒤판과 롤 서보 뒤 면 사이 틈(back_gap_mm)보다 작아야 한다."""
    E = float(P.stop_check.pla_e_mpa)
    G = E / (2 * (1 + float(P.stop_check.pla_poisson)))
    B = guard_boxes(P)
    blk, back = B["block"], B["back"]
    t_side = float(B["steps_in"][0][1][1] - B["steps_in"][0][0][1])
    bx, bz = float(blk[1][0] - blk[0][0]), float(blk[1][2] - blk[0][2])
    L = float(blk[1][1] - blk[0][1]) - t_side                    # 두 옆판 가운데 사이
    I = bz * bx ** 3 / 12.0                                       # 앞쪽(x) 굽힘 — 약한 쪽
    sig = (F * L / 8.0) * (bx / 2.0) / I
    h_side = float(B["steps_in"][0][1][2] - B["steps_in"][0][0][2])   # 옆판 뒤 끝 높이
    tau = 1.5 * (F / 2.0) / (t_side * h_side)
    lx = float(B["steps_in"][0][1][0] - B["steps_in"][0][0][0])    # 옆판 뒤 끝(가장 깊은 계단) 길이 — 전단 처짐 길이
    defl = 5.0 * F * L ** 3 / (384.0 * E * I) + (F / 2.0) * lx / (5.0 / 6.0 * G * t_side * h_side)
    svo = {p.name: p for p in __import__("cad.assemblies.robot", fromlist=["x"]).assembly(P)["parts"]}["l_hip_roll_servo"].add[0].bounds()
    gap = float(svo[0][0] - back[1][0])                           # 롤 서보 뒤 면 − 뒤판 앞 면
    a_in = float(P.stop_check.allow_mpa.inlayer)
    return {"F_n": F, "span_mm": round(L, 2), "block_mm": [bx, bz], "sigma_mpa": round(sig, 2), "tau_side_mpa": round(tau, 2),
            "ratio": round(max(sig, tau) / a_in, 3), "deflect_mm": round(defl, 4), "back_gap_mm": round(gap, 2)}


# ---------------------------------------------------------------- 모델 만들기
def _guard_names(P, m) -> list:
    from sim.stage3.stage37 import guard_geoms
    return sorted(m.geom(g).name for g in guard_geoms(P, m))


def _stop_contacts_off(P, m, table) -> list:
    """다른 몸체 쌍으로 닿는 관절 정지턱의 정지턱 상자 geom 이름(힘줄 한계가 정지턱 — 접촉은 끈다)."""
    from sim.scripts import stops34 as S
    M = S.Model(P)
    names = set()
    for key, row in table.items():
        if row.get("contact"):                               # 어깨 선반은 접촉이 정지턱 — 끄지 않는다
            continue
        for a, b in row.get("pairs") or []:
            try:
                ba, bb = int(m.geom_bodyid[m.geom(a).id]), int(m.geom_bodyid[m.geom(b).id])
            except KeyError:
                continue
            if m.body_parentid[ba] == bb or m.body_parentid[bb] == ba:
                continue
            for g in (a, b):
                gi = M.m.geom(g).id
                if M.is_stop(gi):
                    names.add(g)
    out = set()
    for g in names:                                          # 오른쪽 거울
        out.add(g)
        if g.startswith("l_"):
            out.add("r_" + g[2:])
        elif g.startswith("torso_top__"):
            pass
    if any(g.startswith("torso_top__") for g in names):      # 몸통 윗덮개 막이는 좌우가 한 부품 — 오른쪽 막이 번호도
        k0 = int(P.stop_round.torso_top.skip)
        from cad.parts.stops import stop_prims
        from cad.assemblies import robot as rb
        n_all = len({p.name: p for p in rb.assembly(P)["parts"]}["torso_top"].add)
        n_st = len(stop_prims(P, "torso_top"))
        first = n_all - n_st
        for i in range(first + k0, n_all):
            out.add(f"torso_top__{i}")
    return sorted(out)


def pad_geoms(P, txt: str) -> str:
    """발 자기 충돌을 실제 고무 패드 모양으로(cad foot_pad 기본 형상 — 둘레 3 mm 들임, 안쪽 모서리 R17, 뒤꿈치 홈): 패드 geom은 부품끼리만
    (contype·conaffinity 2), 발바닥 접촉 상자('_foot__sole…', 발판 크기 직사각형)는 바닥과만(contype 4). 발바닥 상자 모서리가 실제 패드보다
    6 mm 가까이 커서 롤 서보에 닿는 것으로 잘못 세던 것을 고친다(v0.14, 3.7 세 번째 중간)."""
    from cad.assemblies import robot as rb
    A = rb.assembly(P)
    parts = {p.name: p for p in A["parts"]}
    for side in ("l", "r"):
        txt = re.sub(rf'(<geom name="{side}_foot__sole[a-z_]*" [^>]*?)contype="1" conaffinity="1"', r'\1contype="4" conaffinity="1"', txt)
        L = A["links"][f"{side}_foot"]
        lines = []
        for i, pr in enumerate(parts[f"{side}_foot_pad"].add):
            rel = [(pr.center[k] - L.origin[k]) / 1000.0 for k in range(len(pr.center))]
            if pr.kind == "box":
                shape = 'type="box" size="%g %g %g"' % tuple(s / 2 / 1000.0 for s in pr.size)
            else:
                r, ln = pr.size
                shape = 'type="cylinder" size="%g %g"' % (r / 1000.0, ln / 2 / 1000.0)
            lines.append(f'<geom name="{side}_foot_pad__{i}" {shape} pos="{rel[0]:g} {rel[1]:g} {rel[2]:g}" mass="0" '
                         f'contype="2" conaffinity="2" group="1" rgba="0.1 0.1 0.1 1"/>')
        anchor = f'<site name="{side}_foot__sole"'
        k = txt.index(anchor)
        txt = txt[:k] + "\n".join(lines) + "\n" + txt[k:]
        txt = plate_off_floor(P, txt, side, parts[f"{side}_foot"])
    return txt


def plate_off_floor(P, txt: str, side: str, foot) -> str:
    """굴림 발판(v0.18, params foot_parts.rocker): 발판의 붙이는 상자는 평평한 외곽 그대로라 굽은 아랫면보다 아래로 나온다(뒤꿈치 끝 0.6~1.6 mm, 앞 끝 4 mm).
    그 상자들(발판 두께 안의 기본 형상)은 바닥과 닿지 않게 하고 부품끼리만 닿게 둔다 — 바닥과는 접촉 조각('_foot__sole…', cad.parts.leg.sole_pieces)이 닿는다.
    받침판·원판·덧살처럼 발판 위로 올라온 형상은 그대로(넘어져 누웠을 때 바닥에 닿는다). 평발이면 아무것도 바꾸지 않는다."""
    from cad.parts.leg import rocker
    from sim.scripts import collapse34 as c34
    if rocker(P) is None:
        return txt
    z_top = min(pr.bounds()[0][2] for pr in foot.add) + float(P.skeleton.foot_plate)
    n_all = 0
    for i, pr in enumerate(foot.add):
        if pr.bounds()[1][2] > z_top + float(P.stage2_checks.bed_tol):
            continue
        txt, n = re.subn(rf'(<geom name="{side}_foot__{i}" [^>]*?contype="{c34.PRIM}" )conaffinity="{c34.PRIM | c34.FLOOR}"', rf'\1conaffinity="{c34.PRIM}"', txt, count=1)
        n_all += n
    assert n_all > 0, f"{side}_foot: 발판 높이의 기본 형상을 찾지 못함"
    return txt


def build_xml(P, src_path, mode="judge", table=None, guard=None, info=None, k_scale=None) -> str:
    """판정 모델 글자. src_path: 단계 3 MJCF(부품 접촉 꺼짐).
    mode 'judge'(v0.15 스프링 — 판정), 'constraint'(v1.14 구속 모델 — 참고), 'default'(MuJoCo 기본 20 ms — 참고).
    k_scale: {'관절:lo|hi': 배수} — 설계 검토용(그 정지턱 K만 바꿔 본다)."""
    from sim.stage3 import recheck36 as r36
    txt, excl = r36._shutdown_model(str(src_path))
    txt = pad_geoms(P, txt)                                  # 모든 모드(기하 정확도 — 단단함과 상관없음)
    if info is not None:
        info["exclude"] = excl
    if mode == "default":
        return txt
    if mode not in ("judge", "constraint"):
        raise ValueError(mode)
    table = table if table is not None else stop_table(P)
    m = mujoco.MjModel.from_xml_string(txt)
    imp = " ".join(f"{v:g}" for v in solimp(P))
    tmin = tc_min(P)
    lines, tcs = [], {}
    for key, row in table.items():
        if row.get("contact"):                               # 어깨 선반: 접촉으로 둔다(아래)
            continue
        K = row["K_nm_rad"]
        if K is None:                                        # 처짐 계산이 없는 곳(원래 닿는 곳) — 가장 단단한 값
            K = math.inf
        K = K * float((k_scale or {}).get(key, 1.0))
        for j, s, sg in mirror(key):
            jid = m.joint(j).id
            Ahat = float(m.dof_invweight0[m.jnt_dofadr[jid]])
            th = math.radians(sg * row["stop_deg"])
            rng = (th, BIG) if s == "lo" else (-BIG, th)
            period = math.sqrt(1.0 / (Ahat * K)) if math.isfinite(K) and K > 0 else 0.0     # √(I_eff ÷ K)
            e = {"Ahat": round(Ahat, 3), "K_nm_rad": None if not math.isfinite(K) else round(K, 1), "stop_deg": round(sg * row["stop_deg"], 2),
                 "sqrt_I_over_K_ms": round(period * 1000.0, 3)}
            if mode == "judge" and period >= tmin:           # 스프링: 정지 각 밖에서만 토크 = −K × 넘은 각(죽은 구간 힘줄)
                lines.append(f'    <fixed name="sp__{j}__{s}" limited="false" springlength="{rng[0]:.6f} {rng[1]:.6f}" stiffness="{K:.6g}" damping="0">'
                             f'<joint joint="{j}" coef="1"/></fixed>')
                e.update(kind="spring")
            else:                                            # 구속: v1.14는 정적 강성 맞춤, v0.15 판정 모델의 단단한 정지턱은 가장 단단한 값
                tc = tc_from_k(P, K, Ahat) if mode == "constraint" else tmin
                lines.append(f'    <fixed name="lim__{j}__{s}" limited="true" range="{rng[0]:.6f} {rng[1]:.6f}" solreflimit="{tc:.6g} 1" '
                             f'solimplimit="{imp}"><joint joint="{j}" coef="1"/></fixed>')
                e.update(kind="constraint", tc_s=round(tc, 5))
            tcs[f"{j}:{s}"] = e
    limited = sorted({k.split(":")[0] for k in tcs})
    for j in limited:                                        # 관절 한계는 끈다(힘줄이 대신)
        txt, n = re.subn(rf'(<joint name="{re.escape(j)}" type="hinge"[^>]*?) range="', r'\1 limited="false" range="', txt, count=1)
        if n != 1:
            raise ValueError(f"관절 줄을 찾지 못함: {j}")
    # 정지턱 역할 접촉: 가드·날개(우선순위 1, 구속 — 처짐 계산 K, 가장 단단한 값 tc_min)
    g = guard if guard is not None else guard_k(P)
    gnames = _guard_names(P, m)
    nc = float(P.stage3.judge.n_contact)
    gt = {}
    for nm in gnames:
        b = int(m.geom_bodyid[m.geom(nm).id])
        part = "fin" if "_ankle_link__" in nm else "guard"
        other = m.body((nm[:2] + ("hip_roll_link" if part == "fin" else "ankle_link"))).id
        Ahat = float(m.body_invweight0[b, 0] + m.body_invweight0[other, 0])
        tc = tc_from_k(P, g["K_n_m"] / nc, Ahat)
        gt[nm] = {"tc_s": round(tc, 5), "Ahat": round(Ahat, 3)}
        txt, n = re.subn(rf'(<geom name="{re.escape(nm)}" [^>]*?)/>', rf'\1 priority="1" solref="{tc:.6g} 1" solimp="{imp}"/>', txt, count=1)
        if n != 1:
            raise ValueError(f"geom 줄을 찾지 못함: {nm}")
    # 어깨 선반(v0.15): 평판 geom도 정지턱 역할 접촉 — 면 안 누름 처짐에서 구한 단단함(가장 단단한 값 tc_min)
    sh = table.get(SHELF_KEY)
    st = {}
    if sh is not None:
        for s in ("l", "r"):
            b0, b1 = m.body("base_link").id, m.body(f"{s}_upper_arm").id
            Ahat = float(m.body_invweight0[b0, 0] + m.body_invweight0[b1, 0])
            tc = tc_from_k(P, sh["K_n_m"] / nc, Ahat)
            for gi in range(m.ngeom):
                nm = m.geom(gi).name or ""
                if nm.startswith(f"{s}_shoulder_shelf__"):
                    st[nm] = {"tc_s": round(tc, 5), "Ahat": round(Ahat, 3)}
                    txt, n = re.subn(rf'(<geom name="{re.escape(nm)}" [^>]*?)/>', rf'\1 priority="1" solref="{tc:.6g} 1" solimp="{imp}"/>', txt, count=1)
                    if n != 1:
                        raise ValueError(f"geom 줄을 찾지 못함: {nm}")
    off = _stop_contacts_off(P, m, table)
    for nm in off:
        txt, n = re.subn(rf'(<geom name="{re.escape(nm)}" [^>]*?)contype="\d+" conaffinity="\d+"', r'\1contype="0" conaffinity="0"', txt, count=1)
    if "<tendon>" in txt:
        txt = txt.replace("<tendon>", "<tendon>\n" + "\n".join(lines), 1)
    else:
        txt = txt.replace("</mujoco>", "  <tendon>\n" + "\n".join(lines) + "\n  </tendon>\n</mujoco>")
    if info is not None:
        info.update({"mode": mode, "limits": tcs, "guard": g, "guard_tc": gt, "shelf_tc": st, "contacts_off": off, "n_contact": nc})
    return txt


def write(P, src_path, name, mode="judge", table=None, info=None) -> str:
    """모델 글자를 out/sim/에 쓴다(같으면 다시 쓰지 않음 — 일꾼들이 같이 읽는다). 경로."""
    txt = build_xml(P, src_path, mode, table, info=info)
    SIM_DIR.mkdir(parents=True, exist_ok=True)
    path = SIM_DIR / f"{name}.xml"
    if not path.exists() or path.read_text(encoding="utf-8") != txt:
        tmp = path.with_suffix(f".{__import__('os').getpid()}.tmp")
        tmp.write_text(txt, encoding="utf-8")
        tmp.replace(path)
    return str(path)


def limit_map(m) -> dict:
    """힘줄 한계 번호 → (관절, 'lo'|'hi') — 구속으로 둔 정지턱."""
    out = {}
    for t in range(m.ntendon):
        nm = m.tendon(t).name
        if nm.startswith("lim__"):
            _, j, s = nm.split("__")
            out[t] = (j, s)
    return out


def spring_map(m) -> dict:
    """스프링 정지턱 힘줄 번호 → (관절, 'lo'|'hi', K N·m/rad, 정지 각 rad)."""
    out = {}
    for t in range(m.ntendon):
        nm = m.tendon(t).name
        if nm.startswith("sp__"):
            _, j, s = nm.split("__")
            lo, hi = (float(x) for x in m.tendon_lengthspring[t])
            out[t] = (j, s, float(m.tendon_stiffness[t]), lo if s == "lo" else hi)
    return out


def stop_angles(m) -> dict:
    """(관절, 방향) → 정지 각 rad(스프링·구속 힘줄 모두) — 넘침을 재는 기준."""
    out = {}
    for t in range(m.ntendon):
        nm = m.tendon(t).name
        if nm.startswith("sp__"):
            _, j, s = nm.split("__")
            lo, hi = (float(x) for x in m.tendon_lengthspring[t])
            out[(j, s)] = lo if s == "lo" else hi
        elif nm.startswith("lim__"):
            _, j, s = nm.split("__")
            lo, hi = (float(x) for x in m.tendon_range[t])
            out[(j, s)] = lo if s == "lo" else hi
    return out


def servo_geoms(m) -> dict:
    """geom 번호 → 서보 부품 이름('l_knee_servo' 등, 몸체 상자)."""
    out = {}
    for g in range(m.ngeom):
        nm = m.geom(g).name
        if "_servo__" in nm:
            out[g] = nm.rsplit("__", 1)[0]
    return out


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("table",))
    a = ap.parse_args()
    P = load()
    if a.what == "table":
        info = {}
        build_xml(P, ROOT / "software" / "sim" / "mjcf" / "robot_stage3_xmc.xml", "judge", info=info)
        for k, v in sorted(info["limits"].items()):
            tail = f"구속 tc {v['tc_s'] * 1000:5.2f} ms" if v.get("kind") == "constraint" else "스프링"
            print(f"{k:24s} 정지 {v['stop_deg']:8.2f}°  K {v['K_nm_rad']}  Â {v['Ahat']:8.2f}  √(I/K) {v['sqrt_I_over_K_ms']:6.2f} ms  {tail}")
        print("가드", json.dumps(info["guard"], ensure_ascii=False))
        print("가드·날개 tc", {k: v["tc_s"] for k, v in list(info["guard_tc"].items())[:3]}, "…")
        print("어깨 선반 tc", {k: v["tc_s"] for k, v in list(info.get("shelf_tc", {}).items())[:2]}, "…")
        print("접촉 끈 정지턱 상자", info["contacts_off"])
        OUT.parent.mkdir(parents=True, exist_ok=True)
        old = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}
        from sim.stage3.gate import _clean
        old["table"] = _clean(info | {"exclude": [list(x) for x in info.get("exclude", [])]})
        OUT.write_text(json.dumps(old, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
