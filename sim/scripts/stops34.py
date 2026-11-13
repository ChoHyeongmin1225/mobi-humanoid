"""단계 3.4 정지턱 점검(SPEC v1.5 8장·3.3 답 4·v1.7).

관절마다 범위 끝에서 바깥으로 돌려 처음 닿는 각(범위 + 5°가 목표)과 닿는 쌍, 그 자세에서 서보(몸체·혼)와 다른 부품 사이 틈
(1.0 mm 이상), 12.6 V 스톨 토크로 눌렀을 때 닿는 점의 힘·정지턱 뿌리 굽힘 응력(층 사이/층 안 허용)·처짐을 낸다.
무릎은 고관절 −25° 이하(params stop_check.knee_hip_pitch)에서 틈을 다시 본다. 어깨 피치는 몸통 윗덮개 막이에 닿는다.

    python -m sim.scripts.stops34        # 표 출력 + out/reports/stage34_stops.json
"""
from __future__ import annotations

import json
import math

import mujoco
import numpy as np

from cad import ROOT
from cad.assemblies import robot as rb
from cad.params import load
from cad.parts.stops import stop_prims
from sim.scripts import gen_mjcf2, sweep2

HINGE = mujoco.mjtJoint.mjJNT_HINGE
MM = 1000.0
OUT = ROOT / "out" / "reports" / "stage34_stops.json"
XYZ = "xyz"
PROT_TOL = 0.05            # 정지턱 상자가 몸체 상자 밖으로 내민 것으로 보는 길이(mm)
SHELF = "_shoulder_shelf"   # 어깨 롤 안쪽 정지턱 선반 부품 이름 끝(v0.15)
WING_PITCH = -90.0         # 날개 정지턱을 볼 어깨 피치(팔을 앞으로 든 자세 — 선반이 듣지 않는다)


class Model:
    """단계 2 MJCF(정지턱·막이 포함)와 부품 목록."""

    def __init__(self, P=None):
        self.P = P = P or load()
        self.A = rb.assembly(P)
        self.m = mujoco.MjModel.from_xml_string(gen_mjcf2.build_xml(P))
        self.d = mujoco.MjData(self.m)
        self.parts = {p.name: p for p in self.A["parts"]}
        self.links = self.A["links"]
        self.n_stop = {p.name: len(stop_prims(P, p.name)) for p in self.A["parts"]}
        self.geoms = [g for g in range(self.m.ngeom) if self.m.geom(g).name and self.m.geom(g).name != "floor"]

    def name(self, g):
        return self.m.geom(g).name

    def part_prim(self, g):
        part, i = self.name(g).rsplit("__", 1)
        p = self.parts[part]
        return p, p.add[int(i)], int(i)

    def is_stop(self, g):
        p, _, i = self.part_prim(g)
        if p.name.endswith(SHELF):                      # v0.15 어깨 선반 평판(따로 출력) — 통째로 정지턱
            return True
        return i >= len(p.add) - self.n_stop[p.name]

    def kind(self, g):
        return self.part_prim(g)[0].kind

    def body(self, g):
        return self.m.body(self.m.geom_bodyid[g]).name

    def subtree(self, body_id):
        m = self.m
        out = set()
        for b in range(m.nbody):
            p = b
            while p > 0:
                if p == body_id:
                    out.add(b)
                    break
                p = m.body_parentid[p]
        return out

    def pose(self, q):
        sweep2.set_pose(self.m, self.d, q)

    def dist(self, g1, g2, cap=6.0):
        ft = np.zeros(6)
        return mujoco.mj_geomDistance(self.m, self.d, g1, g2, cap / MM, ft) * MM, ft * MM


def classes_for(joint):
    """v0.14: 어깨 롤도 몸통(base_link)과 닿는 것을 본다 — 어깨 롤 안쪽 정지턱이 위팔이 몸통 옆판에 기대는 모양(SPEC v1.14 8장 어깨)."""
    return ("same", "torso") + (("arm",) if ("shoulder_pitch" in joint or "shoulder_roll" in joint) else ())


def _contacts(M, mov, classes):
    m, d = M.m, M.d
    out = set()
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist > 0:
            continue
        g1, g2 = c.geom1, c.geom2
        b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
        if (b1 in mov) == (b2 in mov):
            continue
        if sweep2.classify((M.body(g1), M.body(g2))) not in classes:
            continue
        if "arm" in classes and sweep2.classify((M.body(g1), M.body(g2))) == "arm" and "base_link" not in (M.body(g1), M.body(g2)):
            continue                                   # 어깨 피치·롤: 팔 쪽은 몸통(막이·옆판)과 닿는 것만 — 팔–머리는 범위 안 간섭(감시)
        out.add((min(g1, g2), max(g1, g2), i))
    return out


def first_hit(M, joint, sign, end, base, step=0.05, span=8.0):
    """범위 끝 end에서 sign 쪽으로 span까지: 처음 닿는 각과 닿는 geom 쌍·접촉 번호. 시작 자세(base, 관절 0)에서 이미 닿는 쌍은 뺀다."""
    m = M.m
    jid = m.joint(joint).id
    mov = M.subtree(m.jnt_bodyid[jid])
    cls = classes_for(joint)
    M.pose({**base, joint: base.get(joint, 0.0)})
    start = {(a, b) for a, b, _ in _contacts(M, mov, cls)}
    k = 0
    while k * step <= span + 1e-9:
        a = end + sign * k * step
        M.pose({**base, joint: a})
        new = [(g1, g2, i) for g1, g2, i in _contacts(M, mov, cls) if (g1, g2) not in start]
        if new:
            return a, new
        k += 1
    return None, []


def in_range_hits(M, joint, sign, end, base, step=0.5):
    """관절 0(또는 base 값)에서 범위 끝까지 돌릴 때 새로 닿는 쌍(있으면 안 됨) — (각, geom 이름 쌍)."""
    m = M.m
    jid = m.joint(joint).id
    mov = M.subtree(m.jnt_bodyid[jid])
    cls = classes_for(joint)
    b0 = base.get(joint, 0.0)
    M.pose({**base, joint: b0})
    start = {(a, b) for a, b, _ in _contacts(M, mov, cls)}
    out = []
    n = int(abs(end - b0) / step + 1e-9)
    for k in range(1, n + 1):
        a = b0 + sign * k * step
        M.pose({**base, joint: a})
        new = {(M.name(g1), M.name(g2)) for g1, g2, _ in _contacts(M, mov, cls) if (g1, g2) not in start}
        if new:
            out.append((round(a, 2), sorted(new)))
    return out


def servo_gaps(M, joint, angle, base, cap=6.0):
    """그 자세에서 서보(몸체·혼)와 다른 부품 사이 거리 — 관절과 함께 바뀌는 쌍만(관절 0과 0.05 넘게 다른 쌍)."""
    m = M.m
    jid = m.joint(joint).id
    mov = M.subtree(m.jnt_bodyid[jid])
    cls = classes_for(joint)
    S = [g for g in M.geoms if M.kind(g) in ("servo", "horn")]
    M.pose({**base, joint: angle})
    rows = []
    for s in S:
        for g in M.geoms:
            if g == s or m.geom_bodyid[g] == m.geom_bodyid[s]:
                continue
            if (m.geom_bodyid[s] in mov) == (m.geom_bodyid[g] in mov):
                continue
            if sweep2.classify((M.body(s), M.body(g))) not in cls:
                continue
            if "arm" in cls and "base_link" not in (M.body(s), M.body(g)) and sweep2.classify((M.body(s), M.body(g))) == "arm":
                continue                               # 어깨 피치: 팔–머리는 범위 안 간섭(감시) — 정지턱 틈에 넣지 않음
            v, _ = M.dist(s, g, cap)
            if v < cap:
                rows.append((v, s, g))
    M.pose({**base, joint: base.get(joint, 0.0)})
    out = []
    for v, s, g in rows:
        v0, _ = M.dist(s, g, 80.0)
        if abs(v0 - v) > 0.05:
            out.append((round(v, 2), M.name(s), M.name(g)))
    return sorted(out)


def cases(M, sides=("l",)):
    """(관절, 방향, 범위 끝, 다른 관절 자세) — 왼쪽(또는 sides)과 목. 무릎 굽힘은 고관절 피치 −45°에서(편 채로는 범위 안에서 닿음)."""
    P, m = M.P, M.m
    out = []
    for i in range(m.njnt):
        if m.jnt_type[i] != HINGE:
            continue
        j = m.joint(i).name
        if not (j.startswith(tuple(f"{s}_" for s in sides)) or j.startswith("neck")):
            continue
        lo, hi = P.joint_ranges[j]
        for sign, end in ((+1, float(hi)), (-1, float(lo))):
            base = {f"{j[0]}_hip_pitch": -45.0} if (j.endswith("_knee") and sign > 0) else {}
            inner = j.endswith("_shoulder_roll") and (sign < 0) == (j[0] == "l")
            shelf = inner and "shoulder_shelf" in P and bool(P.shoulder_shelf.get("enabled", True))
            out.append({"joint": j, "sign": sign, "end": end, "base": base, "label": "shelf" if shelf else None})
            if shelf:                                  # v0.15: 팔을 든 자세에서는 어깨판 날개가 정지턱(선반은 팔을 내린 자세에서만 듣는다)
                out.append({"joint": j, "sign": sign, "end": end, "base": {f"{j[0]}_shoulder_pitch": WING_PITCH}, "label": "wing"})
    return out


def design_torque(P, joint):
    """정지턱 설계 하중(SPEC v1.8): XL430 자리 12.6 V 스톨, 무릎 2.0(어느 서보든), 고관절 롤 XM430 전류 제한 토크 → (이름, N·m)."""
    key = joint[2:] if joint[:2] in ("l_", "r_") else joint
    if key == "knee":
        return "무릎 2.0", float(P.actuation.knee_stop_design_torque)
    if key == "hip_roll":
        return "XM430 전류 제한", float(P.actuation.hip_roll_current_limit.torque_nm)
    return "XL430 12.6 V", float(P.stop_check.stall_12v6_nm.XL430)


def _to_base(M, g, p_world, n_world):
    """접촉 점·법선(세계) → 그 geom 부품의 영점 base 좌표(mm)."""
    m, d = M.m, M.d
    b = m.geom_bodyid[g]
    R = d.xmat[b].reshape(3, 3)
    local = R.T @ (np.asarray(p_world) / MM - d.xpos[b]) * MM
    L = M.links[m.body(b).name]
    return np.array(L.origin) + local, R.T @ np.asarray(n_world)


def _root(part, prim, idx):
    """정지턱 상자가 붙은 곳: 같은 부품 다른 상자와 겹치거나 맞닿는 것 가운데 가장 넓게 붙은 것 → (축, 쪽, 뿌리 좌표, 돌출 길이)."""
    lo, hi = (np.array(v) for v in prim.bounds())
    best = None
    for k, q in enumerate(part.add):
        if k == idx or q.kind != "box":
            continue
        qlo, qhi = (np.array(v) for v in q.bounds())
        ov = np.minimum(hi, qhi) - np.maximum(lo, qlo)
        if np.any(ov < -1e-6):
            continue
        area = sorted(np.maximum(ov, 0.0))[1:]
        a = float(area[0] * area[1]) + float(np.prod(np.maximum(ov, 0.0)))
        if best is None or a > best[0]:
            best = (a, qlo, qhi)
    if best is None:
        return None
    _, qlo, qhi = best
    beyond = [(float(hi[k] - qhi[k]), k, +1, float(qhi[k])) for k in range(len(XYZ))] + \
             [(float(qlo[k] - lo[k]), k, -1, float(qlo[k])) for k in range(len(XYZ))]
    L, k, side, plane = max(beyond)
    return {"axis": k, "side": side, "plane": plane, "length": max(L, 0.0)}


def _boxes_touch(a, b, tol=1e-6):
    alo, ahi = (np.array(v) for v in a.bounds())
    blo, bhi = (np.array(v) for v in b.bounds())
    ov = np.minimum(ahi, bhi) - np.maximum(alo, blo)
    return bool(np.all(ov >= -tol)), alo, ahi, blo, bhi, ov


def _group(part, idx, n_stop):
    """맞닿는 정지턱 상자 i와 이어진(겹치거나 맞닿은) 같은 부품 정지턱 상자들."""
    first = len(part.add) - n_stop
    todo, out = [idx], {idx}
    while todo:
        i = todo.pop()
        for k in range(first, len(part.add)):
            if k in out:
                continue
            if _boxes_touch(part.add[i], part.add[k])[0]:
                out.add(k)
                todo.append(k)
    return sorted(out)


def _joint_faces(part, group, n_stop):
    """정지턱 묶음이 부품 몸체(정지턱 아닌 상자)와 붙은 면 모두: [(넓이, 법선 축, 가운데, 두 변 길이, 낮은 모서리, 높은 모서리)]."""
    first = len(part.add) - n_stop
    out = []
    for i in group:
        for k in range(first):
            q = part.add[k]
            ok, alo, ahi, blo, bhi, ov = _boxes_touch(part.add[i], q)
            if not ok:
                continue
            lo, hi = np.maximum(alo, blo), np.minimum(ahi, bhi)
            ext = np.maximum(hi - lo, 0.0)
            # v0.15: 붙은 면 법선은 정지턱이 몸체 상자 밖으로 내민 축 가운데 겹침이 가장 얇은 축 — 같은 층에 놓인 웹(허벅지 뒤 웹과
            # 고관절 원판처럼 두께 방향으로는 내밀지 않는 겹침)을 겹쳐 붙인 면으로 잘못 보지 않게. 내민 축이 없으면(판 속) 예전대로
            prot = np.maximum(np.maximum(blo - alo, ahi - bhi), 0.0)
            cand = [t for t in range(len(XYZ)) if prot[t] > PROT_TOL]
            kax = min(cand, key=lambda t: ext[t]) if cand else int(np.argmin(ext))
            dims = [float(ext[t]) for t in range(len(XYZ)) if t != kax]
            out.append((dims[0] * dims[1], kax, (lo + hi) / 2, dims, lo, hi))
    return out


def _joint(part, group, n_stop):
    """가장 넓은 붙은 면 하나: (넓이, 법선 축, 가운데, 두 변 길이)."""
    faces = _joint_faces(part, group, n_stop)
    return max(faces, key=lambda f: f[0])[:4] if faces else None


def _composite(faces, kax, plane, tol):
    """v0.15: 가장 넓은 면과 법선 축·평면이 같은 붙은 면들을 한 단면으로 합친다(계단 받침처럼 같은 벽에 쌓인 면, L자로 이어 붙은 면).
    서로 겹치는 면은 넓은 것만 센다. 둘 이상일 때만: {A, c(도심), I0, I1(면 안 두 축에 대한 단면 2차 모멘트), d0, d1(도심에서 가장 먼 거리),
    Jp(극 2차 모멘트), rmax, lo, hi(둘레 상자)}. 하나뿐이면 None(예전 계산 그대로)."""
    ij = [t for t in range(len(XYZ)) if t != kax]
    use = []
    for f in sorted((f for f in faces if f[1] == kax and abs(float(f[2][kax]) - plane) <= tol), key=lambda f: -f[0]):
        lo, hi = f[4], f[5]
        if any(min(hi[ij[0]], q[5][ij[0]]) - max(lo[ij[0]], q[4][ij[0]]) > 1e-6 and
               min(hi[ij[1]], q[5][ij[1]]) - max(lo[ij[1]], q[4][ij[1]]) > 1e-6 for q in use):
            continue
        use.append(f)
    if len(use) < 2:
        return None
    A = sum(f[0] for f in use)
    c0 = sum(f[0] * float(f[2][ij[0]]) for f in use) / A
    c1 = sum(f[0] * float(f[2][ij[1]]) for f in use) / A
    I0 = sum(f[3][0] * f[3][1] ** 3 / 12.0 + f[0] * (float(f[2][ij[1]]) - c1) ** 2 for f in use)     # 축 ij[0]에 대한(ij[1] 방향으로 응력이 바뀜)
    I1 = sum(f[3][1] * f[3][0] ** 3 / 12.0 + f[0] * (float(f[2][ij[0]]) - c0) ** 2 for f in use)
    lo = np.min([f[4] for f in use], axis=0)
    hi = np.max([f[5] for f in use], axis=0)
    d0 = max(abs(float(lo[ij[0]]) - c0), abs(float(hi[ij[0]]) - c0))
    d1 = max(abs(float(lo[ij[1]]) - c1), abs(float(hi[ij[1]]) - c1))
    rmax = max(math.hypot(u - c0, v - c1) for f in use for u in (float(f[4][ij[0]]), float(f[5][ij[0]]))
               for v in (float(f[4][ij[1]]), float(f[5][ij[1]])))
    c = np.array(use[0][2], dtype=float)
    c[ij[0]], c[ij[1]] = c0, c1
    return {"A": A, "c": c, "I0": I0, "I1": I1, "d0": d0, "d1": d1, "Jp": I0 + I1, "rmax": rmax, "lo": lo, "hi": hi, "n": len(use)}


def stress_row(M, g, p_base, n_base, F):
    """정지턱 상자 g에 힘 F(N, 방향 n_base)가 닿는 점 p_base에 걸릴 때: 정지턱 묶음이 부품 몸체에 붙은 면의
    누름·굽힘(σ = N/A + M/Z)과 전단·비틂(τ), 붙은 면이 층 면이면 층 사이 허용. 처짐은 붙은 면에서 외팔."""
    P = M.P
    part, prim, idx = M.part_prim(g)
    sc = P.stop_check
    E = float(sc.pla_e_mpa)
    G = E / (2 * (1 + float(sc.pla_poisson)))
    if prim.kind != "box":
        return {"type": "둥근 모서리(막이 기둥)", "part": part.name, "prim": idx}
    lo, hi = (np.array(v) for v in prim.bounds())
    size = hi - lo
    n_stop = M.n_stop[part.name]
    k_stop = idx - (len(part.add) - n_stop)
    emb = P.stop_check.embedded.get(part.name, ()) if "embedded" in sc else ()
    if k_stop in tuple(emb):                     # 판 속 받침: 닿는 면 누름 + 붙은 면 전단(층 안으로 본다)
        n = np.abs(np.asarray(n_base)) / max(np.linalg.norm(n_base), 1e-9)
        k = int(np.argmax(n))
        area = float(np.prod([size[i] for i in range(len(XYZ)) if i != k]))
        side = 2 * size[k] * max(size[i] for i in range(len(XYZ)) if i != k)
        return {"type": "판 속 받침(누름·전단)", "part": part.name, "prim": idx, "stress_mpa": round(F / max(area, 1e-6), 2),
                "shear_mpa": round(F / max(side, 1e-6), 2), "layer": "inlayer", "allow_mpa": float(sc.allow_mpa.inlayer),
                "deflect_mm": 0.0}
    group = _group(part, idx, n_stop)
    j = _joint(part, group, n_stop)
    if j is None:
        return {"type": "붙은 곳 없음(확인 필요)", "part": part.name, "prim": idx}
    _, kax, c, (a, b) = j
    n = np.asarray(n_base) / max(np.linalg.norm(n_base), 1e-9)
    Fv = F * n
    ij = [t for t in range(len(XYZ)) if t != kax]
    comp = None
    if bool(sc.get("attach_composite", True)):
        comp = _composite(_joint_faces(part, group, n_stop), kax, float(c[kax]), float(sc.get("attach_plane_tol", 0.6)))
    up = XYZ.index(part.print_up[1])
    layer = "interlayer" if up == kax else "inlayer"
    if comp is None:
        r = np.asarray(p_base) - c
        Mv = np.cross(r, Fv)
        A = max(a * b, 1e-6)
        Zi = max(a * b * b / 6.0, 1e-6)              # 축 ij[0]에 대한 굽힘(변 b 방향으로 응력이 바뀜)
        Zj = max(b * a * a / 6.0, 1e-6)
        sig = abs(Fv[kax]) / A + abs(Mv[ij[0]]) / Zi + abs(Mv[ij[1]]) / Zj
        tmax, tmin = max(a, b), min(a, b)
        alpha = 1 / 3.0 - 0.21 * tmin / tmax * (1 - tmin ** 4 / (12 * tmax ** 4))
        tau = 1.5 * math.hypot(Fv[ij[0]], Fv[ij[1]]) / A + abs(Mv[kax]) / max(alpha * tmax * tmin * tmin, 1e-6)
        dl, parts_ = _deflect(Fv, r, kax, ij, a, b, E, G)
        jm = [round(a, 2), round(b, 2)]
    else:                                            # 같은 평면에 붙은 면 여럿을 합친 단면(비틂은 붙은 면 안 전단 — 극 2차 모멘트)
        c = comp["c"]
        r = np.asarray(p_base) - c
        Mv = np.cross(r, Fv)
        A = max(comp["A"], 1e-6)
        sig = abs(Fv[kax]) / A + abs(Mv[ij[0]]) * comp["d1"] / max(comp["I0"], 1e-6) + abs(Mv[ij[1]]) * comp["d0"] / max(comp["I1"], 1e-6)
        tau = 1.5 * math.hypot(Fv[ij[0]], Fv[ij[1]]) / A + abs(Mv[kax]) * comp["rmax"] / max(comp["Jp"], 1e-6)
        dl, parts_ = _deflect(Fv, r, kax, ij, a, b, E, G, sect=(A, comp["I0"], comp["I1"], comp["Jp"]))
        a, b = float(comp["hi"][ij[0]] - comp["lo"][ij[0]]), float(comp["hi"][ij[1]] - comp["lo"][ij[1]])      # 둘레 상자(내민 끝 판정용)
        jm = [round(a, 2), round(b, 2), f"면 {comp['n']}개 합침 {A:.0f} mm²"]
    L = float(np.linalg.norm(r))
    row = {"type": "정지턱 묶음 붙은 면", "part": part.name, "prim": idx, "group": group, "joint_axis": XYZ[kax],
           "joint_mm": jm, "lever_mm": round(L, 2), "stress_mpa": round(sig, 2), "shear_mpa": round(tau, 2),
           "layer": layer, "allow_mpa": float(sc.allow_mpa[layer]), "deflect_mm": round(dl, 4), "deflect_parts": parts_}
    cb = c if comp is None else (np.asarray(comp["lo"], dtype=float) + np.asarray(comp["hi"], dtype=float)) / 2
    over = _overhang(P, part, group, prim, p_base, Fv, cb, (a, b), ij, up, E, G)
    if over is not None:
        row["overhang"] = over
        row["deflect_mm"] = round(dl + over["deflect_mm"], 4)        # 붙은 면 + 내민 끝(직렬)
    if bool(sc.get("neck_check", True)):                             # v0.15 4차: 붙은 면보다 가는 목 단면(응력만 — 처짐·단단함 계산은 그대로)
        nk = _neck(P, part, group, kax, float(c[kax]), np.asarray(p_base, dtype=float), Fv, up)
        base_w = max(sig, tau) / float(sc.allow_mpa[layer])
        if nk is not None and max(nk["stress_mpa"], nk["shear_mpa"]) / nk["allow_mpa"] > base_w + 0.005:
            row["neck"] = nk
    return row


def _deflect(Fv, r, kax, ij, a, b, E, G, sect=None):
    """붙은 면(법선 kax, 변 a·b)에서 닿는 점까지(r)의 처짐 어림(mm): 정지턱 묶음을 법선 방향 돌출 길이 Ln의 외팔로 보고
    면 안 두 방향 힘의 굽힘(각 방향 I)·전단, 법선 힘의 누름과 옆 거리만큼의 기울어짐, 비틂(면 안 옆 거리 × 비틂각)을 더한다.
    묶음의 면 안 부분(옆으로 넓은 판)은 제 면 안에서 굳다고 본다 — 옆으로 가늘게 내민 끝은 _overhang이 따로 더한다."""
    Ln = abs(float(r[kax]))
    d0, d1 = float(r[ij[0]]), float(r[ij[1]])
    Fn, F0, F1 = abs(float(Fv[kax])), abs(float(Fv[ij[0]])), abs(float(Fv[ij[1]]))
    A = max(a * b, 1e-6)
    I0 = max(a * b ** 3 / 12.0, 1e-6)            # 축 ij[0]에 대한 굽힘(ij[1] 방향으로 처짐)
    I1 = max(b * a ** 3 / 12.0, 1e-6)
    tmax, tmin = max(a, b), min(a, b)
    J = max((1 / 3.0 - 0.21 * tmin / tmax * (1 - tmin ** 4 / (12 * tmax ** 4))) * tmax * tmin ** 3, 1e-6)
    if sect is not None:                         # v0.15 합친 단면(넓이, I0, I1, 극 2차 모멘트)
        A, I0, I1, J = (max(float(v), 1e-6) for v in sect)
    k = 5.0 / 6.0
    bend = F0 * Ln ** 3 / (3 * E * I1) + F1 * Ln ** 3 / (3 * E * I0) + (F0 + F1) * Ln / (k * G * A)
    axial = Fn * Ln / (E * A) + Fn * d1 * d1 * Ln / (E * I0) + Fn * d0 * d0 * Ln / (E * I1)
    T = abs(d0 * float(Fv[ij[1]]) - d1 * float(Fv[ij[0]]))
    twist = T * Ln / (G * J) * math.hypot(d0, d1)
    return bend + axial + twist, {"bend": round(bend, 4), "axial": round(axial, 4), "twist": round(twist, 4), "Ln_mm": round(Ln, 2)}


def _neck(P, part, group, kax, plane, p, Fv, up):
    """v0.15 4차: 붙은 면(법선 kax, 자리 plane)에서 닿는 점까지 가는 길에 정지턱 묶음이 붙은 면보다 가늘어지는 곳(목)이 있으면 그 단면도 본다.
    길을 묶음 상자 경계에서 토막 내고, 토막마다 그 자리를 지나는 묶음 상자 직사각형들을 합친 단면(I·J는 _overhang과 같은 식)에
    닿는 점의 힘을 실어 σ(누름 + 두 축 굽힘)·τ(전단 + 비틂)를 낸다. 모멘트는 토막의 붙은 면 쪽 끝에서. 가장 나쁜 토막 한 줄.
    비틂: 직사각형 하나면 직사각형 식, 여럿이면 극 2차 모멘트(붙은 면 합성 _composite와 같은 가정)."""
    sc = P.stop_check
    tol = 1e-6
    if abs(float(p[kax]) - plane) < float(sc.get("neck_min_len_mm", 1.0)):
        return None
    a0, a1 = sorted((plane, float(p[kax])))
    boxes = [tuple(np.array(v) for v in part.add[i].bounds()) for i in group if part.add[i].kind == "box"]
    cuts = sorted({a0, a1} | {float(v[kax]) for lo, hi in boxes for v in (lo, hi) if a0 + tol < float(v[kax]) < a1 - tol})
    uv = [k for k in range(len(XYZ)) if k != kax]
    layer = "interlayer" if up == kax else "inlayer"
    allow = float(sc.allow_mpa[layer])
    best = None
    for x0, x1 in zip(cuts[:-1], cuts[1:]):
        if x1 - x0 < tol:
            continue
        mid = (x0 + x1) / 2
        rects = [(float(lo[uv[0]]), float(hi[uv[0]]), float(lo[uv[1]]), float(hi[uv[1]])) for lo, hi in boxes if lo[kax] < mid < hi[kax]]
        if not rects:
            continue
        A = sum((r[1] - r[0]) * (r[3] - r[2]) for r in rects)
        cu = sum((r[1] - r[0]) * (r[3] - r[2]) * (r[0] + r[1]) / 2 for r in rects) / A
        cv = sum((r[1] - r[0]) * (r[3] - r[2]) * (r[2] + r[3]) / 2 for r in rects) / A
        Iu = sum((r[1] - r[0]) * (r[3] - r[2]) ** 3 / 12 + (r[1] - r[0]) * (r[3] - r[2]) * ((r[2] + r[3]) / 2 - cv) ** 2 for r in rects)
        Iv = sum((r[3] - r[2]) * (r[1] - r[0]) ** 3 / 12 + (r[1] - r[0]) * (r[3] - r[2]) * ((r[0] + r[1]) / 2 - cu) ** 2 for r in rects)
        du = max(max(abs(r[0] - cu), abs(r[1] - cu)) for r in rects)
        dv = max(max(abs(r[2] - cv), abs(r[3] - cv)) for r in rects)
        if len(rects) == 1:                                           # 직사각형 하나: 비틂 τ = T ÷ (α · 긴 변 · 짧은 변²)
            w, h = rects[0][1] - rects[0][0], rects[0][3] - rects[0][2]
            L_, s_ = max(w, h), min(w, h)
            tw = 1.0 / max((1 / 3.0 - 0.21 * s_ / L_ * (1 - s_ ** 4 / (12 * L_ ** 4))) * L_ * s_ * s_, 1e-6)
        else:                                                         # 떨어진 직사각형 여럿(양 끝이 판으로 묶인 짧은 토막): 붙은 면 합성과 같이 극 2차 모멘트
            rmax = max(math.hypot(a_ - cu, b_ - cv) for r in rects for a_ in (r[0], r[1]) for b_ in (r[2], r[3]))
            tw = rmax / max(Iu + Iv, 1e-6)
        xs = x0 if abs(x0 - plane) < abs(x1 - plane) else x1          # 붙은 면 쪽 끝(모멘트가 큰 쪽)
        cs = np.zeros(len(XYZ))
        cs[kax], cs[uv[0]], cs[uv[1]] = xs, cu, cv
        Mv = np.cross(np.asarray(p) - cs, Fv)
        sig = abs(Fv[kax]) / A + abs(Mv[uv[0]]) * dv / max(Iu, 1e-6) + abs(Mv[uv[1]]) * du / max(Iv, 1e-6)
        tau = 1.5 * math.hypot(Fv[uv[0]], Fv[uv[1]]) / A + abs(Mv[kax]) * tw
        w_ = max(sig, tau) / allow
        if best is None or w_ > best[0]:
            best = (w_, {"type": "붙은 면과 닿는 점 사이 가장 약한 단면(목)", "section_axis": XYZ[kax], "at_mm": round(xs, 2), "section_mm2": round(A, 1),
                         "n_rect": len(rects), "section_mm": [round(max(r[1] for r in rects) - min(r[0] for r in rects), 2),
                                                             round(max(r[3] for r in rects) - min(r[2] for r in rects), 2)],
                         "stress_mpa": round(sig, 2), "shear_mpa": round(tau, 2), "layer": layer, "allow_mpa": allow})
    return best[1] if best else None


def _overhang(P, part, group, prim, p, Fv, c, dims, ij, up, E, G):
    """닿는 점이 붙은 면 옆으로 벗어나 있으면(붙은 면 가장자리 밖으로 내민 끝) 그 가장자리 면에서 자른 정지턱 묶음 단면
    (그 면을 지나는 묶음 상자 직사각형들을 합친 단면 — 덮개 + 받침 웹 같은 T자도 함께)을 외팔 뿌리로 본다:
    굽힘 σ(합성 단면 I), 전단 τ(1.5 V/A + 비틂 — 얇은 직사각형 합 J), 층(단면 법선이 출력 위 방향이면 층 사이), 처짐."""
    sc = P.stop_check
    lo, hi = (np.array(v) for v in prim.bounds())
    best = None
    for t, half in zip(ij, (dims[0] / 2, dims[1] / 2)):
        out = abs(float(p[t] - c[t])) - half
        if out > 0.05 and (best is None or out > best[0]):
            edge = c[t] + half * (1 if p[t] > c[t] else -1)
            if lo[t] < edge < hi[t]:
                best = (out, t, edge)
    if best is None:
        return None
    Lo, t, edge = best
    uv = [k for k in range(len(XYZ)) if k != t]
    rects = []
    for i in group:
        q = part.add[i]
        if q.kind != "box":
            continue
        qlo, qhi = (np.array(v) for v in q.bounds())
        if qlo[t] < edge < qhi[t]:
            rects.append((float(qlo[uv[0]]), float(qhi[uv[0]]), float(qlo[uv[1]]), float(qhi[uv[1]])))
    A = sum((r[1] - r[0]) * (r[3] - r[2]) for r in rects)
    cu = sum((r[1] - r[0]) * (r[3] - r[2]) * (r[0] + r[1]) / 2 for r in rects) / A
    cv = sum((r[1] - r[0]) * (r[3] - r[2]) * (r[2] + r[3]) / 2 for r in rects) / A
    Iu = sum((r[1] - r[0]) * (r[3] - r[2]) ** 3 / 12 + (r[1] - r[0]) * (r[3] - r[2]) * ((r[2] + r[3]) / 2 - cv) ** 2 for r in rects)
    Iv = sum((r[3] - r[2]) * (r[1] - r[0]) ** 3 / 12 + (r[1] - r[0]) * (r[3] - r[2]) * ((r[0] + r[1]) / 2 - cu) ** 2 for r in rects)
    du = max(max(abs(r[0] - cu), abs(r[1] - cu)) for r in rects)
    dv = max(max(abs(r[2] - cv), abs(r[3] - cv)) for r in rects)
    J, tmax = 0.0, 0.0
    for r in rects:
        w, h = r[1] - r[0], r[3] - r[2]
        L_, s_ = max(w, h), min(w, h)
        J += (1 / 3.0 - 0.21 * s_ / L_ * (1 - s_ ** 4 / (12 * L_ ** 4))) * L_ * s_ ** 3
        tmax = max(tmax, s_)
    cs = np.zeros(len(XYZ))
    cs[t], cs[uv[0]], cs[uv[1]] = edge, cu, cv
    Mv = np.cross(np.asarray(p) - cs, Fv)
    sig = abs(Fv[t]) / A + abs(Mv[uv[0]]) * dv / max(Iu, 1e-6) + abs(Mv[uv[1]]) * du / max(Iv, 1e-6)
    tau = 1.5 * math.hypot(Fv[uv[0]], Fv[uv[1]]) / A + abs(Mv[t]) * tmax / max(J, 1e-6)
    layer = "interlayer" if up == t else "inlayer"
    Fm = float(np.linalg.norm(Fv))
    I = min(Iu, Iv)
    dl = Fm * Lo ** 3 / (3 * E * max(I, 1e-6)) + Fm * Lo / (5.0 / 6.0 * G * A)
    return {"type": "붙은 면 밖으로 내민 끝 단면", "section_axis": XYZ[t], "section_mm2": round(A, 1), "n_rect": len(rects),
            "section_mm": [round(max(r[1] for r in rects) - min(r[0] for r in rects), 2), round(max(r[3] for r in rects) - min(r[2] for r in rects), 2)],
            "lever_mm": round(Lo, 2), "stress_mpa": round(sig, 2), "shear_mpa": round(tau, 2), "layer": layer,
            "allow_mpa": float(sc.allow_mpa[layer]), "deflect_mm": round(dl, 4)}


def guard_rows(M, p_base, n_base, F, side="l"):
    """어깨 막이 힘길: 닿는 점 → 기둥(가로판 위·아래 토막) → 팔(몸통 밖) → 덮개 위 뿌리. 상자 순서는 params stops.torso_top
    (목 팬 2 다음 왼쪽 7: 덮개 위 팔, 몸통 밖 팔, 가로판, 기둥, 기둥 아래 띠, R1 모서리, 위 막대 — 오른쪽 7은 거울)."""
    P = M.P
    sc = P.stop_check
    E = float(sc.pla_e_mpa)
    ex = stop_prims(P, "torso_top")
    k0 = int(P.stop_round.torso_top.skip) + (0 if side == "l" else (len(ex) - int(P.stop_round.torso_top.skip)) // 2)
    A_, B_, X_, C_ = (np.array(ex[k0 + i].bounds()) for i in range(4))
    n = np.asarray(n_base) / max(np.linalg.norm(n_base), 1e-9)
    Fx, Fy, Fz = F * n
    rows = []
    up = XYZ.index(M.parts["torso_top"].print_up[1])
    lay = lambda k: "interlayer" if up == k else "inlayer"     # 응력 방향 k가 출력 위 방향이면 층 사이
    # 기둥 토막: 닿는 점에서 가로판 끝(위 145 또는 아래 122)까지 x 방향 힘으로 굽힘(기둥은 세로 — 응력은 z 방향)
    zc = p_base[2]
    zt = X_[1][2] if zc > X_[1][2] else (X_[0][2] if zc < X_[0][2] else zc)
    arm = abs(zc - zt)
    w, h = C_[1][1] - C_[0][1], C_[1][0] - C_[0][0]
    s_post = abs(Fx) * arm / (w * h * h / 6.0)
    rows.append({"type": "막이 기둥 토막", "arm_mm": round(arm, 2), "section_mm": [round(h, 2), round(w, 2)], "stress_mpa": round(s_post, 2),
                 "shear_mpa": round(1.5 * abs(Fx) / (w * h), 2), "layer": lay(2), "allow_mpa": float(sc.allow_mpa[lay(2)]),
                 "deflect_mm": round(abs(Fx) * arm ** 3 / (3 * E * w * h ** 3 / 12.0), 4)})
    # 팔: 몸통 밖(B)과 덮개 위(A) 뿌리 — 몸통 옆벽 바깥(|y| = keep_y)에서 닿는 점까지 외팔(가로·세로 굽힘 + 비틂), 응력은 y 방향
    L = abs(abs(p_base[1]) - float(P.stop_round.torso_top.keep_y))
    for nm, Bx in (("막이 팔(몸통 밖)", B_), ("막이 팔 뿌리(덮개 위)", A_)):
        bx, bz = Bx[1][0] - Bx[0][0], Bx[1][2] - Bx[0][2]
        sv = abs(Fz) * L / (bx * bz * bz / 6.0)
        sh = abs(Fx) * L / (bz * bx * bx / 6.0)
        T = abs(Fx) * abs(zc - (Bx[0][2] + Bx[1][2]) / 2) + abs(Fz) * abs(p_base[0] - (Bx[0][0] + Bx[1][0]) / 2)
        a, b = max(bx, bz), min(bx, bz)
        tau = T / ((1 / 3.0 - 0.21 * b / a * (1 - b ** 4 / (12 * a ** 4))) * a * b * b)
        Iv, Ih = bx * bz ** 3 / 12.0, bz * bx ** 3 / 12.0
        dl = math.hypot(abs(Fz) * L ** 3 / (3 * E * Iv), abs(Fx) * L ** 3 / (3 * E * Ih))
        rows.append({"type": nm, "arm_mm": round(L, 2), "section_mm": [round(bx, 2), round(bz, 2)], "stress_mpa": round(sv + sh, 2),
                     "shear_mpa": round(tau, 2), "layer": lay(1), "allow_mpa": float(sc.allow_mpa[lay(1)]), "deflect_mm": round(dl, 4)})
    return rows


def shelf_rows(M, p_base, n_base, F):
    """어깨 선반 힘길(v0.15, SPEC v1.15 8장 어깨): 끝면에 안쪽 힘 N(= F) → 평판 면 안 누름 → 몸통 옆벽의 칸막이 선 창살.
    닿는 면 마찰로 위아래 힘 V = μN(큰 μ) → 끝–뿌리 단과 창을 지나는 혀 단면의 굽힘(평판을 눕혀 뽑아 층 안) → 혀 끝은 받침턱·벽기둥(누름) 또는
    나사(당김), 창 위·아래 턱은 옆벽(층 사이 당김). 처짐: 면 안 누름(단단함 K용 deflect_mm)과 끝의 위아래 처짐(vert_deflect_mm — 어깨 피치 서보 밑 틈과 견줌).
    상자 순서는 params shoulder_shelf.plate(끝, 뿌리, 혀 2개)."""
    P = M.P
    sh, sc = P.shoulder_shelf, P.stop_check
    E = float(sc.pla_e_mpa)
    tip, root, tg1, tg2 = (np.array(b, float) for b in sh.plate)
    t = float(tip[1][2] - tip[0][2])
    w_tip, w_root = float(tip[1][0] - tip[0][0]), float(root[1][0] - root[0][0])
    w_tg = float(tg1[1][0] - tg1[0][0]) + float(tg2[1][0] - tg2[0][0])
    y_c, y_step, y_wall = abs(float(p_base[1])), float(tip[0][1]), float(root[0][1])
    L1, L2 = y_c - y_step, y_step - y_wall
    t_wall = float(P.print.min_wall_servo_mount)
    lg, ps = sh.ledge, sh.post
    y_seat = (float(ps.y[0]) + float(ps.y[1])) / 2                      # 혀 끝이 눌리는 자리(벽기둥 가운데)
    Lb = (y_wall - t_wall / 2) - y_seat                                # 창 턱 ~ 혀 받침 거리
    mu = max(float(x) for x in sh.mu)
    bv = sh.get("end_bevel")
    beta = math.radians(float(bv.deg)) if bv else 0.0
    # 위아래 힘: 수직면이면 마찰이 다 걸릴 때 μN(위). 끝면을 β 기울이면 법선 성분 N·sinβ(아래)와 마찰 0~μN·cosβ(위)의 합 —
    # 범위 [−N·sinβ, (μ·cosβ − sinβ)·N] 가운데 큰 쪽으로 본다(방향은 어느 쪽이든 같은 단면이 받는다)
    kv = max(math.sin(beta), mu * math.cos(beta) - math.sin(beta))
    N, V = float(F), kv * float(F)
    ez = abs(float(p_base[2]) - float(tip[0][2] + tip[1][2]) / 2)       # 안쪽 힘이 판 가운데 면에서 벗어난 높이
    a_in, a_out = float(sc.allow_mpa.inlayer), float(sc.allow_mpa.interlayer)
    t_tg = float(tg1[1][2] - tg1[0][2])                                 # 혀 두께(몸통 안 — 끝·뿌리보다 두꺼울 수 있다)
    I1, I2, It = w_tip * t ** 3 / 12, w_root * t ** 3 / 12, w_tg * t_tg ** 3 / 12
    M1 = V * L1 + N * ez
    M2 = V * (L1 + L2) + N * ez
    mull = float(sh.window_x[1][0]) - float(sh.window_x[0][1])          # 창 사이 창살 폭
    win = sum(float(b) - float(a) for a, b in sh.window_x)
    R2 = M2 / Lb                                                       # 혀 받침(누름) 또는 나사(당김)
    R1 = V + R2                                                        # 창 턱이 받는 힘 → 옆벽
    d_y = N * (L1 / (E * w_tip * t) + L2 / (E * w_root * t)) + N * t_wall / (E * mull * t)      # 면 안 누름 + 창살 눌림
    d_2 = V * L2 ** 3 / (3 * E * I2) + V * L1 * L2 ** 2 / (2 * E * I2)
    th2 = V * L2 ** 2 / (2 * E * I2) + V * L1 * L2 / (E * I2)
    th_w = M2 * Lb / (3 * E * It)                                      # 혀(창 턱–받침 사이 단순 보)가 창 턱에서 도는 각
    d_v = V * L1 ** 3 / (3 * E * I1) + d_2 + th2 * L1 + th_w * (L1 + L2)
    gap = float(sh.servo_gap_mm)
    rows = [
        {"type": "선반 끝 누름·굽힘(끝–뿌리 단)", "section_mm": [round(w_tip, 1), t], "stress_mpa": round(N / (w_tip * t) + M1 / (w_tip * t * t / 6), 2),
         "shear_mpa": round(1.5 * V / (w_tip * t), 2), "layer": "inlayer", "allow_mpa": a_in, "deflect_mm": round(d_y, 4)},
        {"type": "선반 뿌리 굽힘(몸통 옆벽 바깥 면)", "section_mm": [round(w_root, 1), t], "stress_mpa": round(M2 / (w_root * t * t / 6), 2),
         "shear_mpa": round(1.5 * V / (w_root * t), 2), "layer": "inlayer", "allow_mpa": a_in, "deflect_mm": round(d_y, 4)},
        {"type": "선반 혀 굽힘(창을 지나는 곳)", "section_mm": [round(w_tg, 1), t_tg], "stress_mpa": round(M2 / (w_tg * t_tg * t_tg / 6), 2),
         "shear_mpa": round(1.5 * R1 / (w_tg * t_tg), 2), "layer": "inlayer", "allow_mpa": a_in, "deflect_mm": round(d_y, 4),
         "vert_deflect_mm": round(d_v, 3), "vert_gap_mm": gap, "mu": mu, "bevel_deg": round(math.degrees(beta), 2), "v_over_n": round(kv, 3),
         "V_n": round(V, 1), "seat_n": round(R2, 1)},
        {"type": "창살 누름(칸막이 선)", "section_mm": [round(mull, 1), t], "stress_mpa": round(N / (mull * t), 2), "shear_mpa": 0.0,
         "layer": "inlayer", "allow_mpa": a_in, "deflect_mm": round(d_y, 4)},
        {"type": "창 위 옆벽 당김(층 사이)", "section_mm": [round(win, 1), t_wall], "stress_mpa": round(R1 / (win * t_wall), 2), "shear_mpa": 0.0,
         "layer": "interlayer", "allow_mpa": a_out, "deflect_mm": round(d_y, 4), "edge_n": round(R1, 1)},
    ]
    return rows


def _resultants(d, pairs, frac):
    """닿는 쌍마다 힘이 걸리는 점(mm, 세계)과 법선: 접촉점이 하나면 그 점. 둘 이상이면(선·면 접촉) 합력 자리 —
    가운데와, 가운데에서 가장 먼 두 접촉점 방향으로 선 길이 × frac만큼 치우친 두 점(v0.15: frac = 1/6 = 한쪽 끝이 0인 삼각형 압력 분포의
    합력 자리. 3.4 계산은 접촉점마다 힘을 전부 실어 frac 0.5와 같았다 — 3 mm 판 끝끼리 닿는 정지턱에 1.5 mm 치우친 가짜 비틂이 생김).
    [(g1, g2, 점, 법선)]."""
    by = {}
    for g1, g2, ci in pairs:
        by.setdefault((g1, g2), []).append(ci)
    out = []
    for (g1, g2), cis in by.items():
        pts = np.array([d.contact[ci].pos * MM for ci in cis])
        nr = np.mean([d.contact[ci].frame[:3] for ci in cis], axis=0)
        nr = nr / max(np.linalg.norm(nr), 1e-9)
        if len(cis) == 1 or frac >= 0.5:
            for ci in cis:
                out.append((g1, g2, d.contact[ci].pos * MM, d.contact[ci].frame[:3].copy()))
            continue
        c = pts.mean(axis=0)
        dm = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=-1)
        i, k = np.unravel_index(int(dm.argmax()), dm.shape)
        L = float(dm[i, k])
        u = (pts[k] - pts[i]) / max(L, 1e-9)
        out.append((g1, g2, c, nr))
        if L > 1e-6 and frac > 0:
            out.append((g1, g2, c + frac * L * u, nr))
            out.append((g1, g2, c - frac * L * u, nr))
    return out


def check(P=None, sides=("l",), knee_scan=True, only=None):
    """only = [(관절, 방향 +1/−1)]이면 그것만(설계 도구용)."""
    M = Model(P)
    P, m, d = M.P, M.m, M.d
    sc = P.stop_check
    rows = []
    for c in cases(M, sides):
        j, sign, end, base = c["joint"], c["sign"], c["end"], c["base"]
        if only is not None and (j, sign) not in only:
            continue
        rolls = [None]
        if "shoulder_pitch" in j:
            rolls = [float(r) * (1 if j[0] == "l" else -1) for r in sc.shoulder_rolls]
        for roll in rolls:
            b = dict(base)
            if roll is not None:
                b[f"{j[0]}_shoulder_roll"] = roll
            hit, pairs = first_hit(M, j, sign, end, b)
            row = {"joint": j, "dir": "+" if sign > 0 else "-", "end": end, "base": b,
                   "stop": None if hit is None else round(hit, 2), "beyond": None if hit is None else round(abs(hit - end), 2)}
            if c.get("label"):
                row["label"] = c["label"]
            if hit is None:
                rows.append(row)
                continue
            M.pose({**b, j: hit})
            row["pairs"] = sorted({(M.name(g1), M.name(g2)) for g1, g2, _ in pairs})
            row["pla_only"] = all(M.part_prim(g1)[0].printed and M.part_prim(g2)[0].printed for g1, g2, _ in pairs)
            gaps = servo_gaps(M, j, hit, b)
            row["servo_gap"] = gaps[0] if gaps else None
            if roll is not None and roll != float(sc.shoulder_rolls[0]) * (1 if j[0] == "l" else -1):
                rows.append(row)                 # 롤마다는 정지 각·틈만
                continue
            # 힘·응력: 닿는 점(접촉 가운데 정지턱 쪽), 관절 축
            M.pose({**b, j: hit})
            jid = m.joint(j).id
            o, ax = d.xanchor[jid] * MM, d.xaxis[jid]
            label, tq = design_torque(P, j)
            tau = tq * MM                                                 # N·mm
            row["servo"] = label
            row["stall_nmm"] = tau
            forces = []
            for g1, g2, p, nrm in _resultants(d, pairs, float(sc.get("line_ecc_frac", 0.5))):
                rv = p - o
                rperp = rv - np.dot(rv, ax) * ax
                r = float(np.linalg.norm(rperp))
                lever = abs(float(np.dot(np.cross(rv, nrm), ax)))
                F_r = tau / max(r, 1e-6)
                F_n = tau / max(lever, 1e-6)
                for g in (g1, g2):
                    if not M.is_stop(g):
                        continue
                    pb, nb = _to_base(M, g, p, nrm)
                    part = M.part_prim(g)[0].name
                    # 힘 = 스톨 토크 ÷ 닿는 반지름(사용자 정의, 3.3 답 4). 법선 방향으로 버티는 힘 F_n(≥ F_r)은 참고로만 적는다
                    if part == "torso_top" and M.part_prim(g)[2] >= len(M.parts["torso_top"].add) - M.n_stop["torso_top"] + int(P.stop_round.torso_top.skip):
                        st = guard_rows(M, pb, nb, F_r, "l" if pb[1] > 0 else "r")
                    elif part.endswith(SHELF):
                        st = shelf_rows(M, pb, nb, F_r)
                    else:
                        st = [stress_row(M, g, pb, nb, F_r)]
                    forces.append({"geom": M.name(g), "r_mm": round(r, 2), "lever_mm": round(lever, 2), "F_r_n": round(F_r, 1),
                                   "F_n_n": round(F_n, 1), "point": [round(float(x), 2) for x in pb], "rows": st})
            if not forces:
                g1, g2, ci = pairs[0]
                con = d.contact[ci]
                rv = con.pos * MM - o
                r = float(np.linalg.norm(rv - np.dot(rv, ax) * ax))
                forces.append({"geom": f"{M.name(g1)}–{M.name(g2)}", "r_mm": round(r, 2), "F_r_n": round(tau / max(r, 1e-6), 1),
                               "rows": [{"type": "원래 닿는 곳(정지턱 상자 없음)"}]})
            row["forces"] = forces
            rows.append(row)
    knee = []
    if knee_scan:
        lo, hi, st = sc.knee_hip_pitch
        for s in sides:
            j = f"{s}_knee"
            stop = float(P.joint_ranges[j][1]) + float(P.stage2_checks.stop_margin)
            for hp in np.arange(float(lo), float(hi) + 1e-9, float(st)):
                g = servo_gaps(M, j, stop, {f"{s}_hip_pitch": float(hp)})
                knee.append({"hip_pitch": float(hp), "knee": stop, "servo_gap": g[0] if g else None})
    return {"rows": rows, "knee_scan": knee}


def ratios(s):
    """한 응력 행(+ 내민 끝 단면 + 목 단면): [(σ/허용, τ/허용)] — 허용은 사용자 값(층 사이 10, 층 안 20 MPa)을 σ·τ에 같이 쓴다."""
    out = []
    for r in (s, s.get("overhang"), s.get("neck")):
        if r and "stress_mpa" in r:
            out.append((r["stress_mpa"] / r["allow_mpa"], r.get("shear_mpa", 0.0) / r["allow_mpa"]))
    return out


def worst_ratio(f):
    out = 0.0
    for r in f.get("rows", []):
        for a, b in ratios(r):
            out = max(out, a, b)
    return out


NAMES = {"neck_pan": "목 팬", "neck_tilt": "목 틸트", "l_shoulder_pitch": "어깨 피치", "l_shoulder_roll": "어깨 롤", "l_elbow": "팔꿈치",
         "l_hip_yaw": "고관절 요", "l_hip_roll": "고관절 롤", "l_hip_pitch": "고관절 피치", "l_knee": "무릎", "l_ankle_pitch": "발목 피치",
         "l_ankle_roll": "발목 롤"}
SHAPE = {("neck_pan", "+"): "윗덮개 막이 상자", ("neck_pan", "-"): "윗덮개 막이 상자",
         ("neck_tilt", "+"): "목 브래킷 앞 옆벽(두께 3, 바닥판·앞벽에 이음)", ("neck_tilt", "-"): "목 브래킷 뒷벽 바깥 선반 두 쪽(두께 4.5)",
         ("l_shoulder_pitch", "+"): "윗덮개 어깨 막이", ("l_shoulder_pitch", "-"): "윗덮개 어깨 막이",
         ("l_shoulder_roll", "+"): "어깨 윗판 위 탭(출력 +y로 세로 벽)", ("l_shoulder_roll", "-"): "어깨판 옆 날개(두께 4)",
         ("l_elbow", "+"): "아래팔 바깥판 끝면 갈비 + 바깥면 받침(L자 벽)", ("l_elbow", "-"): "손목 위 기둥 + 받침",
         ("l_hip_yaw", "+"): "윗판 뒤 탭", ("l_hip_yaw", "-"): "윗판 바깥 팔(윗판 연장, 폭 24.7) + 낮은 기둥",
         ("l_hip_roll", "+"): "롤 링크 옆판 홈 채움(판 속 받침)", ("l_hip_roll", "-"): "롤 링크 옆판 홈 채움(판 속 받침)",
         ("l_hip_pitch", "+"): "롤 링크 뒤판을 옆판 층까지 넓힘 + 이", ("l_hip_pitch", "-"): "앞 덮개(두께 3.5) + 받침 웹(2.4)",
         ("l_knee", "+"): "허벅지 옆판을 뒤로 넓힘", ("l_knee", "-"): "정강이 윗판 받침",
         ("l_ankle_pitch", "+"): "발목 묶음 뒤판 뒤 덧댐(1.4) + 끝면 코 + 아랫판 아래 판", ("l_ankle_pitch", "-"): "발–정강이(원래 닿는 곳)",
         ("l_ankle_roll", "+"): "발 혼 판 웹 갈비", ("l_ankle_roll", "-"): "발 혼 판 웹 갈비"}


SHAPE_LABEL = {"shelf": "몸통 옆 선반(따로 출력한 평판 5 mm — 팔을 내린 자세)", "wing": "어깨판 옆 날개(두께 4 — 팔을 든 자세, 선반 뒤)"}


def passes(P, r):
    """한 행 판정과 (비, 처짐 최대): 범위 + 4.5~5.5°, 출력물끼리, 서보 틈 ≥ servo_gap_min, 처짐 < 서보 틈, (σ 또는 τ) ≤ 허용."""
    g = r.get("servo_gap")
    w = max([worst_ratio(f) for f in r.get("forces", [])] or [0.0])
    dmax = max([q.get("deflect_mm", 0.0) for f in r.get("forces", []) for q in f["rows"]] or [0.0])
    hi = math.inf if r.get("label") == "wing" else 5.5       # v0.15 날개(팔 든 자세용)는 선반 뒤에 — 서보 틈 1.0만 지키면 된다
    ok = (r.get("beyond") is not None and 4.5 <= r["beyond"] <= hi and bool(r.get("pla_only"))
          and (g is None or (g[0] >= P.stop_check.servo_gap_min and dmax < g[0])) and w <= 1.0)
    for f in r.get("forces", []):                              # 선반: 끝의 위아래 처짐 < 어깨 피치 서보 밑 틈
        for q in f["rows"]:
            if "vert_gap_mm" in q and not q["vert_deflect_mm"] < q["vert_gap_mm"]:
                ok = False
    return ok, w, dmax


def table_md(P, R) -> str:
    """보고서 정지턱 힘 표(방향마다 한 줄, 어깨 피치는 롤 −5° 행 — 다른 롤은 정지 각·틈만 같은지 본다)."""
    lines = ["| 정지턱 | 정지 각 | 설계 하중 | 닿는 반지름 mm | 힘 N | 받는 모양 | 붙은 면 σ · τ / 허용 MPa | 내민 끝 단면 σ · τ / 허용 | 비 | 처짐 mm | 서보 틈 mm | 판정 |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    seen = set()
    lay = lambda s: "층 사이" if s == "interlayer" else "층 안"
    for r in R["rows"]:
        key = (r["joint"], r["dir"])
        if (key, r.get("label")) in seen:
            continue
        seen.add((key, r.get("label")))
        forces = r.get("forces", [])
        best = None
        for f in forces:
            for q in f["rows"]:
                w = worst_ratio({"rows": [q]})
                if best is None or w > best[0]:
                    best = (w, f, q)
        _, f, q = best if best else (0.0, forces[0] if forces else {}, {})
        ok, w, dmax = passes(P, r)
        g = r.get("servo_gap")
        jt = (f"{q['stress_mpa']:.2f} · {q.get('shear_mpa', 0):.2f} / {q['allow_mpa']:.0f}({lay(q['layer'])})" if "stress_mpa" in q
              else "–(" + q.get("type", "정지턱 상자 없음") + ")")
        o = q.get("overhang")
        ot = f"{o['stress_mpa']:.2f} · {o['shear_mpa']:.2f} / {o['allow_mpa']:.0f}({lay(o['layer'])})" if o else "–"
        lines.append(f"| {NAMES[r['joint']]} {r['dir']} | {r['stop']}° | {design_torque(P, r['joint'])[1]:.2f} N·m | {f.get('r_mm', '–')} | "
                     f"{f.get('F_r_n', '–')} | {SHAPE_LABEL.get(r.get('label'), SHAPE.get(key, ''))} | {jt} | {ot} | {w:.2f} | {dmax:.3f} | {g[0] if g else '–'} | {'✓' if ok else '✗'} |")
    return "\n".join(lines) + "\n"


def main():
    P = load()
    R = check(P)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(R, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    md = table_md(P, R)
    OUT.with_suffix(".md").write_text(md, encoding="utf-8")
    for r in R["rows"]:
        gap = r.get("servo_gap")
        ok, w, dmax = passes(P, r)
        print(f"{r['joint']:18s} {r['dir']} 끝 {r['end']:7.1f} 정지 {r['stop']} (너머 {r['beyond']}) PLA끼리 {r.get('pla_only')} "
              f"서보 틈 {gap[0] if gap else '–'} {gap[1] + '↔' + gap[2] if gap else ''} 비 {w:.2f} 처짐 {dmax:.3f} {'✓' if ok else '✗'}")
    ks = [k for k in R["knee_scan"] if k["servo_gap"]]
    if ks:
        w = min(ks, key=lambda k: k["servo_gap"][0])
        print("무릎 정지턱(120°) 고관절 −25° 이하 서보 틈 최소:", w)
    print("표:", OUT.with_suffix(".md"))
    return R


if __name__ == "__main__":
    main()
