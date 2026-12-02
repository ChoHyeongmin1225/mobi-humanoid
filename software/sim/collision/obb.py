"""펌웨어 자기 충돌 감시 모델(SPEC v1.3 3장·6장): MJCF 충돌 형상 → 부품 상자(OBB)와 감시 쌍.

- OBB: MJCF 충돌 형상(상자·원기둥)을 링크마다 감싸는 상자들. 원기둥은 계단 상자로 감싸고, 겉면이 원래 형상에서
  merge_tol보다 멀어지지 않는 동안 상자를 합친다(merge_boxes). 부품이 영점에서 축 정렬로 지어져 상자 축 = 링크 축이다.
  그래서 펌웨어는 링크마다 회전을 한 번만 구하고 상자마다 가운데만 옮긴다.
- 판정: 감시 쌍마다 두 상자를 margin/2씩 부풀려 분리축 15개로 겹침을 본다(Gottschalk·Ericson OBB 검사). 실제 거리가
  margin보다 작으면 반드시 겹친다(모서리 쪽은 더 일찍 막는다 = 안전 쪽).
- 감시 쌍: 다른 링크에 있는 형상 쌍 중 관절 범위 안 어딘가에서 search_mm 안으로 가까워지는 것. 부모-자식 링크 쌍은
  둘 사이 관절 하나로만 움직이므로 관절 범위(펌웨어가 목표를 범위로 자름)와 단계 2 한 관절 훑기로 지킨다.
- 여유: 기본 self_collision.margin_mm(5). 꼭 써야 하는 자세에서 그만큼 떨어지지 않으면 쌍마다 줄이되 3 아래로는 두지 않는다.

    python -m sim.collision.build      # sim/collision/obb.yaml, 접촉 지도, 시험 사례
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

MM = 1000.0
EPS = 1e-6


def geom_shapes(m) -> list:
    """충돌 형상 [{geom, body, link, part, name, kind(box|cyl), c(링크 좌표 mm), h(감싸는 상자 반 길이),
    axis·r·hl(cyl)}]. 부품이 영점에서 축 정렬로 지어져 형상 축도 링크 축과 나란하다(아니면 멈춘다)."""
    out = []
    for g in range(m.ngeom):
        if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        name = m.geom(g).name
        if "__" not in name:
            continue
        s = m.geom_size[g] * MM
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, m.geom_quat[g])
        R = R.reshape(3, 3)
        if not np.allclose(np.abs(R), np.round(np.abs(R)), atol=1e-6):
            raise ValueError(f"{name}: 링크 축과 나란하지 않은 형상")
        b = int(m.geom_bodyid[g])
        o = {"geom": g, "body": b, "link": m.body(b).name, "part": name.split("__")[0], "name": name,
             "c": m.geom_pos[g] * MM}
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            o.update(kind="box", h=np.abs(R) @ s[:3])
        elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            k = int(np.argmax(np.abs(R[:, 2])))
            h = np.full(3, s[0])
            h[k] = s[1]
            o.update(kind="cyl", h=h, axis=k, r=float(s[0]), hl=float(s[1]))
        else:
            continue
        out.append(o)
    return out


def shape_distance(P, shapes) -> np.ndarray:
    """점 P[n,3]에서 형상들까지 가장 가까운 거리[n](원기둥은 정확히)."""
    best = np.full(len(P), np.inf)
    for o in shapes:
        q = P - o["c"]
        if o["kind"] == "box":
            d = np.linalg.norm(np.maximum(np.abs(q) - o["h"], 0.0), axis=1)
        else:
            k = o["axis"]
            uv = [i for i in range(3) if i != k]
            rad = np.maximum(np.linalg.norm(q[:, uv], axis=1) - o["r"], 0.0)
            ax = np.maximum(np.abs(q[:, k]) - o["hl"], 0.0)
            d = np.hypot(rad, ax)
        best = np.minimum(best, d)
    return best


def poly_excess(k: int) -> float:
    """원기둥을 축 둘레로 90°/k씩 돌린 정사각 상자 k개의 공통 부분(정 4k각형)으로 감쌌을 때 원 밖으로 나오는 거리(반지름 비)."""
    return 1 / math.cos(math.radians(45.0 / k)) - 1


def _rot(axis: int, deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    R = np.eye(3)
    i, j = [n for n in range(3) if n != axis]
    R[i, i], R[i, j], R[j, i], R[j, j] = c, -s, s, c
    return R


def stair_excess(n: int) -> float:
    """원기둥을 상자 n개 계단(합)으로 감쌌을 때 원 밖으로 가장 많이 나오는 거리(반지름 비)."""
    phi = np.radians(np.arange(n + 1) * 90.0 / n)
    return float(np.max(np.hypot(np.cos(phi[:-1]), np.sin(phi[1:]))) - 1)


def fine_element(o, tol: float, k_max: int = 4, n_max: int = 8) -> dict:
    """고운 판정 요소. 상자 형상은 그 상자 하나.

    원기둥은 두 가지로 감싸고 둘 다 '가깝다'일 때만 가깝다고 본다(둘 다 원기둥을 감싸므로 안전 쪽):
    - and: 축 둘레로 90°/k씩 돌린 정사각 상자 k개의 공통 부분(하나라도 떨어지면 떨어짐 — 빠른 거르기).
    - union: 계단 상자 n개의 합(모두 떨어져야 떨어짐 — 판이 비스듬히 다가올 때도 원 밖 tol 이하).
    {"and": [(c, R, h)], "union": [(c, R, h)]} — R 열 = 상자 축(링크 좌표).
    """
    if o["kind"] == "box":
        b = [(o["c"].copy(), np.eye(3), o["h"].copy())]
        return {"and": b, "union": b}
    k = 1
    while k < k_max and poly_excess(k) * o["r"] > tol:
        k += 1
    h = np.full(3, o["r"])
    h[o["axis"]] = o["hl"]
    sq = [(o["c"].copy(), _rot(o["axis"], 90.0 * i / k), h.copy()) for i in range(k)]
    n = 1
    while n < n_max and stair_excess(n) * o["r"] > tol:
        n += 1
    ax = o["axis"]
    uv = [i for i in range(3) if i != ax]
    phi = np.radians(np.arange(n + 1) * 90.0 / n)
    st = []
    for i in range(1, n + 1):
        hh = np.empty(3)
        hh[ax] = o["hl"]
        hh[uv[0]] = o["r"] * math.cos(phi[i - 1])
        hh[uv[1]] = o["r"] * math.sin(phi[i])
        st.append((o["c"].copy(), np.eye(3), hh))
    return {"and": sq, "union": st}


def _surface(lo, hi, n):
    """상자 겉면 격자 점(면마다 n × n)."""
    pts = []
    ax = [np.linspace(lo[k], hi[k], n) for k in range(len(lo))]
    for k in range(len(lo)):
        u, v = [ax[i] for i in range(len(lo)) if i != k]
        U, V = np.meshgrid(u, v, indexing="ij")
        for side in (lo[k], hi[k]):
            P = np.empty((U.size, len(lo)))
            P[:, k] = side
            P[:, [i for i in range(len(lo)) if i != k]] = np.stack([U.ravel(), V.ravel()], axis=1)
            pts.append(P)
    return np.concatenate(pts)


def excess(lo, hi, shapes, n=9) -> float:
    """상자 [lo, hi] 겉면의 점이 원래 형상에서 가장 멀리 떨어진 거리(격자 점으로 어림, mm).

    다른 부품은 겉면을 지나야 상자 안에 들어오므로 겉면만 본다 — 닫힌 껍데기(몸통·머리) 안의 빈 곳은 세지 않는다.
    """
    return float(np.max(shape_distance(_surface(lo, hi, n), shapes)))


def merge_boxes(shapes: list, tol: float, fine_tol: float = 0.5) -> list:
    """링크마다 감시 상자 두 겹을 만든다.

    - 고운 요소(판정): 원래 형상 하나에 하나. 상자는 그대로, 원기둥은 돌린 정사각 상자들의 공통 부분과 계단 상자 합
      (fine_element) — 둘 다 여유 안일 때만 막는다.
    - 굵은 상자(거르기): 원기둥은 감싸는 상자로 바꿔, 합친 상자 겉면이 그 기준 형상에서 tol보다 멀어지지 않는 동안 합친다
      (그리디, 작은 벗어남부터). 굵은 상자는 자기 고운 요소를 모두 감싼다.
    고운 요소는 원래 형상을, 굵은 상자는 고운 요소를 감싸므로 감시는 MJCF보다 늦게 막지 않는다.
    """
    out = []
    by_link = {}
    for o in shapes:
        by_link.setdefault(o["body"], []).append(o)
    for body, group in by_link.items():
        ref = [o if o["kind"] == "box" else {**o, "kind": "box"} for o in group]
        lo = [o["c"] - o["h"] for o in group]
        hi = [o["c"] + o["h"] for o in group]
        names = [[o["name"]] for o in group]
        parts = [{o["part"]} for o in group]
        elems = [[{"geom": o["name"], **fine_element(o, fine_tol)}] for o in group]
        ids = list(range(len(group)))
        nxt = len(group)
        cache = {}
        while len(ids) > 1:
            best = None
            for x in range(len(ids)):
                for y in range(x + 1, len(ids)):
                    key = (ids[x], ids[y])
                    if key not in cache:
                        L, H = np.minimum(lo[x], lo[y]), np.maximum(hi[x], hi[y])
                        inside = any(np.all(L >= lo[z] - 1e-9) and np.all(H <= hi[z] + 1e-9) for z in (x, y))
                        cache[key] = (0.0 if inside else excess(L, H, ref), float(np.prod(H - L)))
                    err, vol = cache[key]
                    if err <= tol and (best is None or (err, vol) < best[0]):
                        best = ((err, vol), x, y)
            if best is None:
                break
            _, x, y = best
            lo[x], hi[x] = np.minimum(lo[x], lo[y]), np.maximum(hi[x], hi[y])
            names[x] = names[x] + names[y]
            parts[x] = parts[x] | parts[y]
            elems[x] = elems[x] + elems[y]
            ids[x] = nxt
            nxt += 1
            for arr in (lo, hi, names, parts, ids, elems):
                del arr[y]
        vol = {}
        for o in group:
            vol[o["part"]] = vol.get(o["part"], 0.0) + float(np.prod(2 * o["h"]))
        for L, H, nm, ps, el in zip(lo, hi, names, parts, elems):
            out.append({"body": body, "link": group[0]["link"], "part": max(ps, key=lambda p: vol.get(p, 0.0)),
                        "parts": sorted(ps), "geoms": sorted(set(nm)), "c": (L + H) / 2, "R": np.eye(3),
                        "h": (H - L) / 2, "excess": excess(L, H, ref), "excess_true": excess(L, H, group),
                        "fine": el})
    return out


def body_poses(m, d, angles: dict):
    """관절 각도(deg, 없는 관절은 0) → 링크 위치(mm)·회전. 몸통은 원점에 둔다(상대 자세만 본다)."""
    d.qpos[:] = m.qpos0
    for name, deg in angles.items():
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = math.radians(deg)
    mujoco.mj_kinematics(m, d)
    return d.xpos * MM, d.xmat.reshape(-1, 3, 3).copy()


def world_boxes(boxes, xpos, xmat):
    b = np.array([o["body"] for o in boxes])
    c = np.array([o["c"] for o in boxes])
    R = np.array([o["R"] for o in boxes])
    Rw = np.einsum("nij,njk->nik", xmat[b], R)
    Cw = xpos[b] + np.einsum("nij,nj->ni", xmat[b], c)
    return Cw, Rw


def sat_overlap(Ca, Ra, ha, Cb, Rb, hb, margin):
    """상자 쌍 n개(배열)의 겹침 [n] — 각 상자를 margin/2씩 부풀린다. Ra·Rb 열 = 상자 축(월드)."""
    margin = np.broadcast_to(np.asarray(margin, float), (len(Ca),))
    ha = ha + margin[:, None] / 2
    hb = hb + margin[:, None] / 2
    R = np.einsum("nki,nkj->nij", Ra, Rb)
    t = np.einsum("nki,nk->ni", Ra, Cb - Ca)
    AR = np.abs(R) + EPS
    sep = np.any(np.abs(t) > ha + np.einsum("nij,nj->ni", AR, hb), axis=1)
    tb = np.einsum("nij,ni->nj", R, t)
    sep |= np.any(np.abs(tb) > np.einsum("nij,ni->nj", AR, ha) + hb, axis=1)
    for i in range(3):
        i1, i2 = (i + 1) % 3, (i + 2) % 3
        for j in range(3):
            j1, j2 = (j + 1) % 3, (j + 2) % 3
            ra = ha[:, i1] * AR[:, i2, j] + ha[:, i2] * AR[:, i1, j]
            rb = hb[:, j1] * AR[:, i, j2] + hb[:, j2] * AR[:, i, j1]
            sep |= np.abs(t[:, i2] * R[:, i1, j] - t[:, i1] * R[:, i2, j]) > ra + rb
    return ~sep


def sat_distance(Ca, Ra, ha, Cb, Rb, hb):
    """분리축 거리 [n](mm): 겹침 검사가 막는 가장 큰 여유. sat_overlap(.., margin) == (sat_distance <= margin).

    축 L마다 δ_L = 2(|T·L| − ra − rb) / (Σ|A_k·L| + Σ|B_k·L|)이고 그 최댓값이다. 실제 거리보다 작거나 같다(안전 쪽).
    음수면 부풀리지 않아도 겹친다.
    """
    R = np.einsum("nki,nkj->nij", Ra, Rb)
    t = np.einsum("nki,nk->ni", Ra, Cb - Ca)
    AR = np.abs(R) + EPS
    # A 면 축: Σ|A·L| = 1, Σ|B·L| = Σ_j AR[i,j]
    sb = AR.sum(axis=2)
    best = np.max(2 * (np.abs(t) - ha - np.einsum("nij,nj->ni", AR, hb)) / (1 + sb), axis=1)
    tb = np.einsum("nij,ni->nj", R, t)
    sa = AR.sum(axis=1)
    best = np.maximum(best, np.max(2 * (np.abs(tb) - np.einsum("nij,ni->nj", AR, ha) - hb) / (sa + 1), axis=1))
    for i in range(3):
        i1, i2 = (i + 1) % 3, (i + 2) % 3
        for j in range(3):
            j1, j2 = (j + 1) % 3, (j + 2) % 3
            ra = ha[:, i1] * AR[:, i2, j] + ha[:, i2] * AR[:, i1, j]
            rb = hb[:, j1] * AR[:, i, j2] + hb[:, j2] * AR[:, i, j1]
            s = AR[:, i1, j] + AR[:, i2, j] + AR[:, i, j1] + AR[:, i, j2]
            gap = np.abs(t[:, i2] * R[:, i1, j] - t[:, i1] * R[:, i2, j]) - ra - rb
            # 모서리가 거의 나란하면(축 길이 ≈ 0) 이 축은 쓰지 않는다.
            ok = (1 - np.abs(R[:, i, j])) > 1e-4
            best = np.where(ok, np.maximum(best, 2 * gap / s), best)
    return best


# 펌웨어 분리축 검사 연산 수(단정밀 곱·더하기·절댓값·비교 하나를 1로 센다). 순서: A 면 3, B 면 3, 모서리 곱 9.
SAT_SETUP = 24                      # t = Aᵀ(Cb − Ca) 18 + 부풀림 6
SAT_AXIS = [8, 8, 8, 13, 13, 13] + [12] * 9
SAT_CUM = np.cumsum([SAT_SETUP + SAT_AXIS[0]] + SAT_AXIS[1:]).tolist()   # k번째 축에서 갈리면 SAT_CUM[k]
SAT_FULL = SAT_CUM[-1]
LINK_SETUP = 63                     # 링크 쌍마다 R = AᵀB 45 + |R| 18 (상자 쌍들이 같이 쓴다)


def sat_first_axis(Ca, Ra, ha, Cb, Rb, hb, margin):
    """상자 쌍마다 처음 갈리는 축 번호(0~14), 겹치면 15. 펌웨어가 조기 종료할 때 연산 수 어림용."""
    margin = np.broadcast_to(np.asarray(margin, float), (len(Ca),))
    ha = ha + margin[:, None] / 2
    hb = hb + margin[:, None] / 2
    R = np.einsum("nki,nkj->nij", Ra, Rb)
    t = np.einsum("nki,nk->ni", Ra, Cb - Ca)
    AR = np.abs(R) + EPS
    sep = []
    for i in range(3):
        sep.append(np.abs(t[:, i]) > ha[:, i] + np.einsum("nj,nj->n", AR[:, i, :], hb))
    tb = np.einsum("nij,ni->nj", R, t)
    for j in range(3):
        sep.append(np.abs(tb[:, j]) > np.einsum("ni,ni->n", AR[:, :, j], ha) + hb[:, j])
    for i in range(3):
        i1, i2 = (i + 1) % 3, (i + 2) % 3
        for j in range(3):
            j1, j2 = (j + 1) % 3, (j + 2) % 3
            ra = ha[:, i1] * AR[:, i2, j] + ha[:, i2] * AR[:, i1, j]
            rb = hb[:, j1] * AR[:, i, j2] + hb[:, j2] * AR[:, i, j1]
            sep.append(np.abs(t[:, i2] * R[:, i1, j] - t[:, i1] * R[:, i2, j]) > ra + rb)
    S = np.stack(sep, axis=1)
    return np.where(S.any(axis=1), S.argmax(axis=1), 15)


def adjacent_bodies(m) -> set:
    """부모-자식 링크 쌍 {(작은 id, 큰 id)}."""
    out = set()
    for b in range(1, m.nbody):
        p = int(m.body_parentid[b])
        if p > 0:
            out.add((min(b, p), max(b, p)))
    return out


def joint_ranges(m) -> dict:
    out = {}
    for j in range(m.njnt):
        if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
            lo, hi = np.degrees(m.jnt_range[j])
            out[m.joint(j).name] = (float(lo), float(hi))
    return out


class Monitor:
    """감시 모델: 관절 범위 + OBB 쌍 검사. blocked()가 펌웨어가 할 판정과 같다."""

    def __init__(self, m, boxes, pairs, margins):
        self.m, self.d = m, mujoco.MjData(m)
        self.boxes = boxes
        self.pairs = np.asarray(pairs, int).reshape(-1, 2)
        self.margins = np.asarray(margins, float)
        self.h = np.array([o["h"] for o in boxes])
        self.ranges = joint_ranges(m)

    def out_of_range(self, angles: dict) -> list:
        tol = 1e-6
        return [k for k, v in angles.items() if not (self.ranges[k][0] - tol <= v <= self.ranges[k][1] + tol)]

    def hits(self, angles: dict) -> np.ndarray:
        """겹치는 감시 쌍 번호."""
        xpos, xmat = body_poses(self.m, self.d, angles)
        C, R = world_boxes(self.boxes, xpos, xmat)
        a, b = self.pairs[:, 0], self.pairs[:, 1]
        ov = sat_overlap(C[a], R[a], self.h[a], C[b], R[b], self.h[b], self.margins)
        return np.nonzero(ov)[0]

    def blocked(self, angles: dict) -> dict:
        """{'range': [관절], 'obb': [(부품, 부품)]} — 둘 다 비면 통과."""
        k = self.hits(angles)
        parts = sorted({tuple(sorted((self.boxes[i]["part"], self.boxes[j]["part"]))) for i, j in self.pairs[k]})
        return {"range": self.out_of_range(angles), "obb": parts}


def mjcf_contacts(m, d, angles: dict) -> set:
    """MJCF 접촉 {(geom a, geom b)} — 다른 링크끼리, 침투(dist ≤ 0)만."""
    d.qpos[:] = m.qpos0
    for name, deg in angles.items():
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = math.radians(deg)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_collision(m, d)
    out = set()
    for k in range(d.ncon):
        c = d.contact[k]
        if c.dist > 0:
            continue
        a, b = sorted((int(c.geom1), int(c.geom2)))
        if m.geom_bodyid[a] != m.geom_bodyid[b]:
            out.add((a, b))
    return out
