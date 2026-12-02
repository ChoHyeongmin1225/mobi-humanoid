"""자기 충돌 감시 모델 만들기(단계 2.1 A): 감시 쌍 찾기, 쌍마다 여유, obb.yaml, 접촉 지도, 시험 사례.

    python -m sim.collision.build          # 약 3분
    python -m sim.collision.build --fast   # 무작위 자세를 줄여서(시험용)

산출: sim/collision/obb.yaml(생성 파일 — 손으로 고치지 않는다), docs/reports/stage21/map_*.png,
out/reports/stage21_collision.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import time

import mujoco
import numpy as np
import yaml

from cad import ROOT
from cad.params import load
from sim.collision import obb as ob

XML = ROOT / "software" / "sim" / "mjcf" / "robot_stage2.xml"
OUT_YAML = ROOT / "software" / "sim" / "collision" / "obb.yaml"
FIG = ROOT / "docs" / "reports" / "stage21"
REP = ROOT / "out" / "reports" / "stage21_collision.json"
GAIT = ROOT / "software" / "sim" / "collision" / "gait_poses.npz"      # 단계 3 보행 명령(python -m sim.stage3.gate --gait-poses)
SQRT3 = math.sqrt(3)


def _log(t0, msg):
    print(f"[{time.time() - t0:7.1f}s] {msg}", flush=True)


# ------------------------------------------------------------------ 자세
def fk_batch(m, poses):
    d = mujoco.MjData(m)
    X = np.empty((len(poses), m.nbody, 3))
    Q = np.empty((len(poses), m.nbody, 3, 3))
    for k, a in enumerate(poses):
        X[k], Q[k] = ob.body_poses(m, d, a)
    return X, Q


def boxes_batch(boxes, X, Q):
    b = np.array([o["body"] for o in boxes])
    c = np.array([o["c"] for o in boxes])
    R = np.array([o["R"] for o in boxes])
    C = X[:, b] + np.einsum("pnij,nj->pni", Q[:, b], c)
    Rw = np.einsum("pnij,njk->pnik", Q[:, b], R)
    return C, Rw


def _ranges(starts, lens):
    """여러 [start, start + len) 구간을 이은 번호 배열."""
    lens = np.asarray(lens, int)
    if lens.sum() == 0:
        return np.zeros(0, int)
    return np.arange(lens.sum()) - np.repeat(np.cumsum(lens) - lens, lens) + np.repeat(np.asarray(starts, int), lens)


class Fine:
    """고운 요소(원래 형상 하나)와 그 상자 배열. 요소마다 and 상자 범위(공통 부분)와 union 상자 범위(합)."""

    def __init__(self, boxes):
        obbs, ea, eu, box = [], [], [], []
        for o in boxes:
            e0 = len(ea)
            for e in o["fine"]:
                a = len(obbs)
                obbs += [(o["body"], c, R, h) for c, R, h in e["and"]]
                ea.append((a, len(obbs)))
                if e["union"] is e["and"]:
                    eu.append((a, len(obbs)))
                else:
                    u = len(obbs)
                    obbs += [(o["body"], c, R, h) for c, R, h in e["union"]]
                    eu.append((u, len(obbs)))
            box.append((e0, len(ea)))
        self.body = np.array([x[0] for x in obbs])
        self.c = np.array([x[1] for x in obbs])
        self.R = np.array([x[2] for x in obbs])
        self.h = np.array([x[3] for x in obbs])
        self.ea = np.array(ea)
        self.eu = np.array(eu)
        self.el = self.ea
        self.box = box

    def world(self, X, Q):
        C = X[:, self.body] + np.einsum("pnij,nj->pni", Q[:, self.body], self.c)
        R = np.einsum("pnij,njk->pnik", Q[:, self.body], self.R)
        return C, R

    def kids(self, pairs):
        """굵은 쌍마다 고운 요소 쌍 [(e, f)]."""
        out = []
        for a, b in pairs:
            (a0, a1), (b0, b1) = self.box[a], self.box[b]
            ii, jj = np.meshgrid(np.arange(a0, a1), np.arange(b0, b1), indexing="ij")
            out.append(np.stack([ii.ravel(), jj.ravel()], axis=1))
        return out

    def _sub(self, C, R, pp, ep, rng, how):
        e, f = ep[:, 0], ep[:, 1]
        le = rng[e, 1] - rng[e, 0]
        lf = rng[f, 1] - rng[f, 0]
        n = le * lf
        owner = np.repeat(np.arange(len(ep)), n)
        k = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)
        i = rng[e, 0][owner] + k // lf[owner]
        j = rng[f, 0][owner] + k % lf[owner]
        p = pp[owner]
        d = ob.sat_distance(C[p, i], R[p, i], self.h[i], C[p, j], R[p, j], self.h[j])
        if how == "max":
            out = np.full(len(ep), -np.inf)
            np.maximum.at(out, owner, d)
        else:
            out = np.full(len(ep), np.inf)
            np.minimum.at(out, owner, d)
        return out

    def dist(self, C, R, pp, ep):
        """요소 쌍 거리 = max(공통 부분 거리, 합 거리) — 둘 다 실제 거리 이하라 그 큰 쪽도 실제 거리 이하."""
        return np.maximum(self._sub(C, R, pp, ep, self.ea, "max"), self._sub(C, R, pp, ep, self.eu, "min"))

    def axis_cost(self, C, R, p, ep, margins, cum):
        """요소 쌍마다 펌웨어 연산 수(통과 자세): 공통 부분 상자를 차례로 보다 하나라도 갈리면 멈추고, 아니면 합 상자를
        모두 본다."""
        total = 0
        for (e, f), mg in zip(ep, margins):
            for rng, stop_on_sep in ((self.ea, True), (self.eu, False)):
                i0, i1 = rng[e]
                j0, j1 = rng[f]
                ii = np.repeat(np.arange(i0, i1), j1 - j0)
                jj = np.tile(np.arange(j0, j1), i1 - i0)
                ax = ob.sat_first_axis(C[p, ii], R[p, ii], self.h[ii], C[p, jj], R[p, jj], self.h[jj], mg)
                if stop_on_sep:
                    sep = np.nonzero(ax < 15)[0]
                    upto = sep[0] + 1 if len(sep) else len(ax)
                    total += int(cum[ax[:upto]].sum())
                    if len(sep):
                        break
                else:
                    total += int(cum[ax].sum())
        return total


def random_poses(ranges, n, rng):
    names = sorted(ranges)
    lo = np.array([ranges[k][0] for k in names])
    hi = np.array([ranges[k][1] for k in names])
    V = rng.uniform(lo, hi, size=(n, len(names)))
    return [dict(zip(names, map(float, v))) for v in V]


def sole_level(hip, knee):
    """발바닥 수평(몸통 똑바로): 발목 피치 = −(고관절 피치 + 무릎)."""
    return -(hip + knee)


# ------------------------------------------------------------------ 감시 쌍
def candidates(m, boxes):
    adj = ob.adjacent_bodies(m)
    out = []
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            bi, bj = boxes[i]["body"], boxes[j]["body"]
            if bi == bj or (min(bi, bj), max(bi, bj)) in adj:
                continue
            out.append((i, j))
    return np.array(out, int)


def min_distance(m, boxes, pairs, poses, search, batch=100):
    """쌍마다 표본 자세 중 가장 작은 분리축 거리와 그 자세 번호. search보다 먼 것은 +inf."""
    h = np.array([o["h"] for o in boxes])
    rad = np.linalg.norm(h, axis=1)
    a, b = pairs[:, 0], pairs[:, 1]
    reach = rad[a] + rad[b] + SQRT3 * search
    best = np.full(len(pairs), np.inf)
    where = np.full(len(pairs), -1)
    for s in range(0, len(poses), batch):
        X, Q = fk_batch(m, poses[s:s + batch])
        C, R = boxes_batch(boxes, X, Q)
        dc = np.linalg.norm(C[:, a] - C[:, b], axis=2)
        p_idx, k_idx = np.nonzero(dc <= reach[None, :])
        if len(k_idx) == 0:
            continue
        ia, ib = a[k_idx], b[k_idx]
        dist = ob.sat_distance(C[p_idx, ia], R[p_idx, ia], h[ia], C[p_idx, ib], R[p_idx, ib], h[ib])
        order = np.lexsort((dist, k_idx))
        k_s, d_s, p_s = k_idx[order], dist[order], p_idx[order]
        first = np.r_[True, k_s[1:] != k_s[:-1]]
        k_u, d_u, p_u = k_s[first], d_s[first], p_s[first]
        upd = d_u < best[k_u]
        best[k_u[upd]] = d_u[upd]
        where[k_u[upd]] = s + p_u[upd]
    return best, where


def fine_keep(m, boxes, pairs, kids, F, poses, search, batch=50):
    """굵은 쌍마다, 표본 자세 어디선가 search 안으로 오는 고운 요소 쌍만 남긴다(굵은 쌍이 search 안일 때만 잰다)."""
    h = np.array([o["h"] for o in boxes])
    rad = np.linalg.norm(h, axis=1)
    a, b = pairs[:, 0], pairs[:, 1]
    reach = rad[a] + rad[b] + SQRT3 * search
    lens = np.array([len(k) for k in kids])
    off = np.r_[0, np.cumsum(lens)]
    flat = np.concatenate(kids)
    keep = np.zeros(len(flat), bool)
    for s in range(0, len(poses), batch):
        X, Q = fk_batch(m, poses[s:s + batch])
        C, R = boxes_batch(boxes, X, Q)
        dc = np.linalg.norm(C[:, a] - C[:, b], axis=2)
        p_idx, k_idx = np.nonzero(dc <= reach[None, :])
        if len(k_idx) == 0:
            continue
        ia, ib = a[k_idx], b[k_idx]
        dist = ob.sat_distance(C[p_idx, ia], R[p_idx, ia], h[ia], C[p_idx, ib], R[p_idx, ib], h[ib])
        near = dist <= search
        pn, kn = p_idx[near], k_idx[near]
        if len(kn) == 0:
            continue
        Cf, Rf = F.world(X, Q)
        fid = _ranges(off[kn], lens[kn])
        pp = np.repeat(pn, lens[kn])
        df = F.dist(Cf, Rf, pp, flat[fid])
        keep[fid[df <= search]] = True
    return [flat[off[k]:off[k + 1]][keep[off[k]:off[k + 1]]] for k in range(len(kids))]


def pose_distances(m, boxes, pairs, angles, F=None, kids=None):
    """굵은 쌍마다 분리축 거리. F·kids를 주면 고운 요소 쌍 가운데 가장 작은 값(펌웨어 판정 거리)."""
    X, Q = fk_batch(m, [angles])
    C, R = boxes_batch(boxes, X, Q)
    h = np.array([o["h"] for o in boxes])
    a, b = pairs[:, 0], pairs[:, 1]
    coarse = ob.sat_distance(C[0, a], R[0, a], h[a], C[0, b], R[0, b], h[b])
    if F is None:
        return coarse
    Cf, Rf = F.world(X, Q)
    ks = np.concatenate(kids)
    owner = np.repeat(np.arange(len(kids)), [len(k) for k in kids])
    df = F.dist(Cf, Rf, np.zeros(len(ks), int), ks)
    out = np.full(len(kids), np.inf)
    np.minimum.at(out, owner, df)
    return out


def pair_hits(m, boxes, pairs, margins, poses, F=None, kids=None, batch=100):
    """자세마다 여유 안으로 들어온 쌍 번호 목록과 가장 작은 (거리 − 여유).

    F·kids를 주면 펌웨어처럼 두 겹으로 본다: 굵은 쌍이 여유 안이면 그 쌍의 고운 쌍을 보고, 고운 쌍 하나라도 여유 안이면 막는다.
    """
    h = np.array([o["h"] for o in boxes])
    rad = np.linalg.norm(h, axis=1)
    a, b = pairs[:, 0], pairs[:, 1]
    margins = np.asarray(margins, float)
    reach = rad[a] + rad[b] + SQRT3 * margins
    hits = [[] for _ in poses]
    slack = np.full(len(poses), np.inf)
    for s in range(0, len(poses), batch):
        X, Q = fk_batch(m, poses[s:s + batch])
        C, R = boxes_batch(boxes, X, Q)
        dc = np.linalg.norm(C[:, a] - C[:, b], axis=2)
        p_idx, k_idx = np.nonzero(dc <= reach[None, :] + 20.0)
        if len(k_idx) == 0:
            continue
        ia, ib = a[k_idx], b[k_idx]
        dist = ob.sat_distance(C[p_idx, ia], R[p_idx, ia], h[ia], C[p_idx, ib], R[p_idx, ib], h[ib])
        sl = dist - margins[k_idx]
        if F is not None:
            near = sl <= 0
            # 굵은 쌍이 여유 밖이면 그 거리 − 여유가 하한. 여유 안이면 고운 쌍으로 다시 잰다.
            sl = np.where(near, np.inf, sl)
            pn, kn = p_idx[near], k_idx[near]
            if len(kn):
                Cf, Rf = F.world(X, Q)
                lens = np.array([len(kids[k]) for k in kn])
                ks = np.concatenate([kids[k] for k in kn])
                pp = np.repeat(pn, lens)
                owner = np.repeat(np.arange(len(kn)), lens)
                df = F.dist(Cf, Rf, pp, ks)
                dmin = np.full(len(kn), np.inf)
                np.minimum.at(dmin, owner, df)
                sl[np.nonzero(near)[0]] = dmin - margins[kn]
        np.minimum.at(slack, s + p_idx, sl)
        for p, k in zip(p_idx[sl <= 0], k_idx[sl <= 0]):
            hits[s + p].append(int(k))
    return hits, slack


def mjcf_batch(m, poses):
    d = mujoco.MjData(m)
    return [ob.mjcf_contacts(m, d, a) for a in poses]


def link_boxes(boxes, nbody):
    """링크마다 감시 상자를 모두 감싸는 상자(링크 좌표) — 펌웨어 1차 거르기."""
    lo = np.full((nbody, 3), np.inf)
    hi = np.full((nbody, 3), -np.inf)
    for o in boxes:
        lo[o["body"]] = np.minimum(lo[o["body"]], o["c"] - o["h"])
        hi[o["body"]] = np.maximum(hi[o["body"]], o["c"] + o["h"])
    return lo, hi


def mcu_cost(m, boxes, pairs, margins, poses, F, kids, batch=100):
    """자세마다 펌웨어 한 번 판정 연산 수(조기 종료, 겹쳐도 끝까지 본다고 가정 = 위 한계):
    정운동학 + 상자 가운데(굵은·고운) + 링크 쌍(R 공유 + 링크 상자) + 굵은 쌍 + 여유 안 굵은 쌍의 고운 쌍."""
    lo, hi = link_boxes(boxes, m.nbody)
    body = np.array([o["body"] for o in boxes])
    h = np.array([o["h"] for o in boxes])
    margins = np.asarray(margins, float)
    lp = {}
    for k, (i, j) in enumerate(pairs):
        lp.setdefault((body[i], body[j]), []).append(k)
    keys = list(lp)
    la = np.array([k[0] for k in keys])
    lb = np.array([k[1] for k in keys])
    lmargin = np.array([max(margins[v] for v in lp[k]) for k in keys])
    ok = np.isfinite(lo).all(axis=1)
    c = np.where(ok[:, None], (lo + hi) / 2, 0.0)
    hh = np.where(ok[:, None], (hi - lo) / 2, 0.0)
    base = 21 * 60 + len(boxes) * 18 + len(keys) * ob.LINK_SETUP
    cum = np.array(ob.SAT_CUM + [ob.SAT_FULL])
    cost = np.zeros(len(poses))
    narrow = np.zeros(len(poses), int)
    for s in range(0, len(poses), batch):
        X, Q = fk_batch(m, poses[s:s + batch])
        P_ = len(X)
        C = X + np.einsum("pnij,nj->pni", Q, c)
        ax = ob.sat_first_axis(C[:, la].reshape(-1, 3), Q[:, la].reshape(-1, 3, 3), np.tile(hh[la], (P_, 1)),
                               C[:, lb].reshape(-1, 3), Q[:, lb].reshape(-1, 3, 3), np.tile(hh[lb], (P_, 1)),
                               np.tile(lmargin, P_)).reshape(P_, -1)
        cost[s:s + P_] = base + cum[ax].sum(axis=1)
        Cb, Rb = boxes_batch(boxes, X, Q)
        Cf, Rf = F.world(X, Q)
        for p in range(P_):
            pas = np.nonzero(ax[p] == 15)[0]
            if len(pas) == 0:
                continue
            ks = np.concatenate([lp[keys[q]] for q in pas])
            i, j = pairs[ks, 0], pairs[ks, 1]
            ai = ob.sat_first_axis(Cb[p, i], Rb[p, i], h[i], Cb[p, j], Rb[p, j], h[j], margins[ks])
            cost[s + p] += cum[ai].sum()
            near = ks[ai == 15]
            if len(near):
                fk = np.concatenate([kids[k] for k in near])
                fm = np.repeat(margins[near], [len(kids[k]) for k in near])
                # 고운 상자 가운데·회전은 그 굵은 상자가 여유 안일 때만 구한다(가운데 18, 돌린 상자 회전 45 연산).
                used = np.unique(np.concatenate([_ranges(rg[fk[:, c], 0], rg[fk[:, c], 1] - rg[fk[:, c], 0])
                                                 for rg in (F.ea, F.eu) for c in (0, 1)]))
                rot = int(np.sum(~np.all(np.isclose(F.R[used], np.eye(3)), axis=(1, 2))))
                cost[s + p] += F.axis_cost(Cf, Rf, p, fk, fm, cum) + 18 * len(used) + 45 * rot
            narrow[s + p] = len(ks)
    return cost, narrow, len(keys)


def plausible_poses(P, R0, needed, n, rng):
    """감시가 통과시킬 만한 자세: 꼭 써야 하는 자세 둘레(±10°)와 범위 40% 안 무작위."""
    ranges = R0
    names = sorted(ranges)
    out = []
    base = list(needed.values())
    for k in range(n):
        if k % 2 == 0:
            b = base[rng.integers(len(base))]
            a = {j: float(np.clip(b.get(j, 0.0) + rng.uniform(-10, 10), *ranges[j])) for j in names}
        else:
            a = {j: float(rng.uniform(0.4 * ranges[j][0], 0.4 * ranges[j][1])) for j in names}
        out.append(a)
    return out


# ------------------------------------------------------------------ 지도
def map_specs(P, ranges):
    """접촉 지도 5종(+ 경우). [{key, title, a, b, base, sole}]"""
    cb = P.collision_build
    walk = dict(P.stage21_poses.walk_base)
    legs_walk = {k: v for k, v in walk.items() if "shoulder" not in k}
    return [
        {"key": "hip_knee_ankle0", "title": "왼쪽 고관절 피치 × 무릎 (발목 0°)", "a": "l_hip_pitch", "b": "l_knee",
         "base": {}, "sole": False},
        {"key": "hip_knee_sole", "title": "왼쪽 고관절 피치 × 무릎 (발바닥 수평: 발목 = −(고관절 + 무릎))",
         "a": "l_hip_pitch", "b": "l_knee", "base": {}, "sole": True},
        {"key": "roll_lr", "title": "고관절 롤 왼쪽 × 오른쪽 (영점)", "a": "l_hip_roll", "b": "r_hip_roll", "base": {},
         "sole": False},
        {"key": "yaw_zero", "title": "고관절 요 왼쪽 × 오른쪽 (영점)", "a": "l_hip_yaw", "b": "r_hip_yaw", "base": {},
         "sole": False},
        {"key": "yaw_walk", "title": "고관절 요 왼쪽 × 오른쪽 (보행 자세: 무릎 30°)", "a": "l_hip_yaw", "b": "r_hip_yaw",
         "base": legs_walk, "sole": False},
        {"key": "hiproll_shoulderroll", "title": "왼쪽 고관절 롤 × 어깨 롤 (영점)", "a": "l_hip_roll",
         "b": "l_shoulder_roll", "base": {}, "sole": False},
        {"key": "shoulder_elbow", "title": "왼쪽 어깨 피치 × 팔꿈치 (영점)", "a": "l_shoulder_pitch", "b": "l_elbow",
         "base": {}, "sole": False},
    ]


def map_poses(spec, ranges, step):
    (a0, a1), (b0, b1) = ranges[spec["a"]], ranges[spec["b"]]
    va = np.round(np.arange(a0, a1 + 1e-9, step), 6)
    vb = np.round(np.arange(b0, b1 + 1e-9, step), 6)
    cells = []
    for x in va:
        for y in vb:
            ang = {**spec["base"], spec["a"]: float(x), spec["b"]: float(y)}
            ok = True
            if spec["sole"]:
                ank = sole_level(float(x), float(y))
                lo, hi = ranges["l_ankle_pitch"]
                ok = lo - 1e-9 <= ank <= hi + 1e-9
                ang["l_ankle_pitch"] = ank
            cells.append((float(x), float(y), ang, ok))
    return va, vb, cells


# ------------------------------------------------------------------ 자세 이름
def named_pose(P, name: str) -> dict:
    if name == "zero":
        return {}
    for blk in (P.stage21_poses, P.stage2_poses):
        if name in blk:
            return {k: float(v) for k, v in dict(blk[name]).items()}
    raise KeyError(name)


def needed_poses(P) -> dict:
    """꼭 써야 하는 자세: 영점 + stage21_poses.needed + 보행 격자(gait_grid, 두 다리 같게, 발바닥 수평)."""
    out = {"zero": {}}
    out.update({n: named_pose(P, n) for n in P.stage21_poses.needed})
    g = P.stage21_poses.gait_grid
    h0, h1, hs = g.hip_pitch
    k0, k1, ks = g.knee
    for hp in np.arange(h0, h1 + 1e-9, hs):
        for kn in np.arange(k0, k1 + 1e-9, ks):
            ank = sole_level(float(hp), float(kn))
            if ank < g.ankle_min:
                continue
            out[f"gait_h{hp:+.0f}_k{kn:.0f}"] = {f"{s}_{j}": float(v) for s in ("l", "r")
                                                 for j, v in (("hip_pitch", hp), ("knee", kn), ("ankle_pitch", ank))}
    return out


def mirror_pose(P, angles: dict) -> dict:
    """좌우 거울 자세: l_ ↔ r_, x축(롤)·z축(요) 관절은 부호를 바꾸고 y축(피치)은 그대로(관절 부호 규칙)."""
    out = {}
    for j, v in angles.items():
        k = ("r_" + j[2:]) if j.startswith("l_") else ("l_" + j[2:]) if j.startswith("r_") else j
        out[k] = v if P.joints[j].axis == "y" else -v
    return out


def gait_poses(P=None):
    """단계 3 이름값 보행의 명령 목표(정책 주기마다, 범위로 자른 값)와 그 거울 자세 — 꼭 써야 하는 동작.
    거울을 더해 좌우 같은 쌍의 여유가 같게 나오게 한다(보행이 조금 비대칭이라 한쪽만 줄어드는 일을 막음). 파일이 없으면 빈 목록."""
    if not GAIT.exists():
        return [], []
    P = P or load()
    z = np.load(GAIT)
    J = [str(j) for j in z["joints"]]
    Q = z["poses"].astype(float) / 100.0
    poses = [dict(zip(J, map(float, q))) for q in Q]
    labels = [str(x) for x in z["labels"]]
    return poses + [mirror_pose(P, a) for a in poses], labels + [lb + "_m" for lb in labels]


def _pairs_named(boxes, pairs, ks):
    return sorted({tuple(sorted((boxes[pairs[k][0]]["part"], boxes[pairs[k][1]]["part"]))) for k in ks})


def _mjcf_named(m, cons):
    return sorted({tuple(sorted((m.geom(a).name.split("__")[0], m.geom(b).name.split("__")[0]))) for a, b in cons})


# ------------------------------------------------------------------ 만들기
def true_distance(m, d, geoms_a, geoms_b, angles, cap=0.05):
    """원래 MJCF 형상끼리 실제 가장 가까운 거리(mm)."""
    ob.body_poses(m, d, angles)
    best = cap * MM_
    for ga in geoms_a:
        for gb in geoms_b:
            ft = np.zeros(6)
            best = min(best, mujoco.mj_geomDistance(m, d, m.geom(ga).id, m.geom(gb).id, cap, ft) * MM_)
    return best


def build(P, fast=False, t0=None):
    t0 = t0 or time.time()
    cb, sc = P.collision_build, P.self_collision
    # 불러오는 때의 해시를 적는다 — 빌드(약 28분) 도중 MJCF·보행 명령을 다시 만들면 옛 형상으로 만든 결과에 새 해시가 붙지 않게(테스트가 잡는다)
    src_sha = {"sha256": hashlib.sha256(XML.read_bytes()).hexdigest(),
               **({"gait_sha256": hashlib.sha256(GAIT.read_bytes()).hexdigest()} if GAIT.exists() else {})}
    m = mujoco.MjModel.from_xml_path(str(XML))
    ranges = ob.joint_ranges(m)
    shapes = ob.geom_shapes(m)
    needed = needed_poses(P)
    boxes = ob.merge_boxes(shapes, cb.merge_tol_mm, cb.fine_tol_mm)
    F = Fine(boxes)
    _log(t0, f"충돌 형상 {len(shapes)}개 → 굵은 상자 {len(boxes)}개, 고운 요소 {len(F.ea)}개(상자 {len(F.c)}개)")
    cand = candidates(m, boxes)
    rng = np.random.default_rng(cb.seed)
    n_s = cb.samples // 10 if fast else cb.samples
    step = cb.map_step_deg
    specs = map_specs(P, ranges)
    structured = []
    for sp in specs:
        structured += [c[2] for c in map_poses(sp, ranges, step)[2] if c[3]]
    structured += list(needed.values())
    gp, gl = gait_poses(P)
    structured += gp
    poses = random_poses(ranges, n_s, rng) + structured
    best, where = min_distance(m, boxes, cand, poses, sc.margin_mm + cb.search_slack_mm)
    sel = np.nonzero(best <= sc.margin_mm + cb.search_slack_mm)[0]
    pairs = cand[sel]
    kids_all = F.kids(pairs)
    kids = fine_keep(m, boxes, pairs, kids_all, F, poses, sc.margin_mm + cb.search_slack_mm)
    live = np.array([len(k) > 0 for k in kids])
    _log(t0, f"후보 쌍 {len(cand)}개 중 굵은 쌍 {len(pairs)}개 → 고운 쌍이 남는 굵은 쌍 {int(live.sum())}개, "
             f"고운 쌍 {sum(map(len, kids_all))} → {sum(map(len, kids))}개 (표본 {len(poses)}자세)")
    sel = sel[live]
    pairs = pairs[live]
    kids = [k for k, ok in zip(kids, live) if ok]

    # 단계 3 보행: 기본 여유(5 mm)로 막히는 명령 목표를 꼭 써야 하는 자세에 더한다(이름 gait3_…).
    gait_needed = {}
    if gp:
        g_hits, _ = pair_hits(m, boxes, pairs, np.full(len(pairs), float(sc.margin_mm)), gp, F, kids)
        gait_needed = {f"gait3_{lb}": a for lb, a, h in zip(gl, gp, g_hits) if h}
        _log(t0, f"단계 3 보행 명령 {len(gp)}자세 중 기본 여유로 막히는 {len(gait_needed)}자세를 꼭 써야 하는 자세에 더함")

    # 쌍마다 여유: 꼭 써야 하는 자세에서 막지 않게 줄이되 margin_min 아래로는 두지 않는다(고운 상자 거리로).
    margins = np.full(len(pairs), float(sc.margin_mm))
    reduced, stuck = {}, {}
    for name, ang in {**needed, **gait_needed}.items():
        dist = pose_distances(m, boxes, pairs, ang, F, kids)
        for k in np.nonzero(dist <= margins)[0]:
            new = math.floor((dist[k] - 1e-6) / cb.margin_step_mm) * cb.margin_step_mm
            if new >= cb.margin_min_mm:
                margins[k] = new
                reduced.setdefault(int(k), []).append(name)
            else:
                margins[k] = cb.margin_min_mm
                stuck.setdefault(name, []).append(int(k))
    _log(t0, f"여유를 줄인 쌍 {len(reduced)}개, 3 mm로도 막히는 자세 {sorted(stuck)[:20]}{' …' if len(stuck) > 20 else ''}"
             f" ({len(stuck)}개)")
    gait_after = {}
    if gp:
        a_hits, _ = pair_hits(m, boxes, pairs, margins, gp, F, kids)
        gait_after = {"poses": len(gp), "needed": len(gait_needed), "blocked_after": int(sum(bool(h) for h in a_hits)),
                      "blocked_labels": [lb for lb, h in zip(gl, a_hits) if h][:50]}
        _log(t0, f"단계 3 보행 명령: 여유를 정한 뒤 막히는 자세 {gait_after['blocked_after']}개")

    # 확인: 새 무작위 자세에서 (1) MJCF 접촉이면 막는가, (2) 모든 후보 쌍으로 본 감시와 같은가.
    rng_v = np.random.default_rng(cb.seed + 1)
    n_v = cb.validate // 10 if fast else cb.validate
    vposes = random_poses(ranges, n_v, rng_v)
    hits, slack = pair_hits(m, boxes, pairs, margins, vposes, F, kids)
    full_m = np.full(len(cand), float(sc.margin_mm))
    full_m[sel] = margins
    full_hits, _ = pair_hits(m, boxes, cand, full_m, vposes, F, F.kids(cand))
    cons = mjcf_batch(m, vposes)
    blocked = np.array([bool(h) for h in hits])
    contact = np.array([bool(c) for c in cons])
    full_blocked = np.array([bool(h) for h in full_hits])
    val = {"poses": n_v, "contact": int(contact.sum()), "blocked": int(blocked.sum()),
           "late": int(np.sum(contact & ~blocked)), "missed_vs_all_pairs": int(np.sum(full_blocked & ~blocked)),
           "early": int(np.sum(blocked & ~contact))}
    _log(t0, f"확인 {val}")
    pp = plausible_poses(P, ranges, needed, n_v // 2, np.random.default_rng(cb.seed + 2))
    pp_hits, _ = pair_hits(m, boxes, pairs, margins, pp, F, kids)
    allowed = [a for a, h in zip(pp, pp_hits) if not h]
    cost, narrow, n_lp = mcu_cost(m, boxes, pairs, margins, allowed + list(needed.values()), F, kids)
    cost_v, narrow_v, _ = mcu_cost(m, boxes, pairs, margins, vposes[:n_v // 4], F, kids)
    timing = mcu_timing(P, len(boxes), len(F.c), len(pairs), n_lp, cost, narrow, len(allowed), cost_v)
    _log(t0, f"OpenCR 어림 {timing}")
    return {"m": m, "src_sha": src_sha, "ranges": ranges, "shapes": shapes, "boxes": boxes, "F": F, "kids": kids, "pairs": pairs,
            "margins": margins, "cand": len(cand), "best": best[sel], "reduced": reduced, "stuck": stuck,
            "needed": needed, "gait_needed": gait_needed, "gait": gait_after, "val": val, "timing": timing,
            "specs": specs, "samples": len(poses)}


def mcu_timing(P, n_boxes, n_fine, n_pairs, n_link_pairs, cost, narrow, n_allowed, cost_any):
    """연산 수 → OpenCR 시간 어림(µs). 통과 자세는 겹침 없이 끝까지 본다(가장 오래 걸리는 쪽).
    cost_any: 아무 자세(대부분 막힘)에서 겹친 쌍이 맨 끝에 나온다고 보고 끝까지 본 값 — 위 한계."""
    cb = P.collision_build
    us = cb.cycles_per_flop / cb.mcu_hz * 1e6
    return {"boxes": n_boxes, "fine_boxes": n_fine, "pairs": n_pairs, "link_pairs": n_link_pairs,
            "allowed_poses": n_allowed, "narrow_max": int(narrow.max()), "narrow_p99": int(np.percentile(narrow, 99)),
            "ops_max": int(cost.max()), "ops_p99": int(np.percentile(cost, 99)),
            "us_max": round(float(cost.max()) * us, 1), "us_p99": round(float(np.percentile(cost, 99)) * us, 1),
            "us_any_pose_max": round(float(cost_any.max()) * us, 1), "cycles_per_op": float(cb.cycles_per_flop)}


# ------------------------------------------------------------------ 시험
CATS = ("free", "early", "blocked", "late", "na")


def out_of_range(ranges, angles: dict) -> list:
    tol = 1e-6
    return [k for k, v in angles.items() if not (ranges[k][0] - tol <= v <= ranges[k][1] + tol)]


def eval_poses(R, poses):
    """[(MJCF 접촉 집합, 감시가 막는 쌍 번호, 범위 밖 관절, 가장 작은 거리 − 여유)] — 펌웨어 판정(두 겹)."""
    m = R["m"]
    hits, slack = pair_hits(m, R["boxes"], R["pairs"], R["margins"], poses, R["F"], R["kids"])
    cons = mjcf_batch(m, poses)
    return [(c, h, out_of_range(R["ranges"], a), s) for c, h, a, s in zip(cons, hits, poses, slack)]


def category(contact: bool, blocked: bool) -> str:
    return {(False, False): "free", (False, True): "early", (True, True): "blocked", (True, False): "late"}[
        (contact, blocked)]


def eval_map(R, spec, step):
    va, vb, cells = map_poses(spec, R["ranges"], step)
    res = eval_poses(R, [c[2] for c in cells])
    grid = np.empty((len(va), len(vb)), object)
    first_pairs = {}
    for idx, ((x, y, ang, ok), (con, hit, out, _)) in enumerate(zip(cells, res)):
        i, j = divmod(idx, len(vb))
        cat = "na" if not ok else category(bool(con), bool(hit) or bool(out))
        grid[i, j] = cat
        if cat in ("blocked", "late") and con:
            for p in _mjcf_named(R["m"], con):
                first_pairs[p] = first_pairs.get(p, 0) + 1
    counts = {c: int(np.sum(grid == c)) for c in CATS}
    return {"key": spec["key"], "title": spec["title"], "a": spec["a"], "b": spec["b"], "va": va.tolist(),
            "vb": vb.tolist(), "grid": grid.tolist(), "counts": counts,
            "contact_pairs": sorted(first_pairs.items(), key=lambda kv: -kv[1])[:8], "base": spec["base"]}


def sweep_cases(P, R):
    """단계 2 한 관절 훑기(처음 닿음 표)를 감시 모델로 다시 돈다: 감시가 처음 막는 각도 ≤ MJCF 처음 닿음이어야 한다."""
    from sim.scripts import sweep2
    m = R["m"]
    step, stop_m = P.sweep.step_deg, P.stage2_checks.stop_margin
    rows = sweep2.sweep(m, step=step, margin=stop_m)
    for joint, base in P.sweep.contexts.items():
        rows += sweep2.sweep(m, joints=[joint], base=dict(base), step=step, margin=stop_m)
    out = []
    for r in rows:
        sign = 1 if r["dir"] == "+" else -1
        b0 = r["base"].get(r["joint"], 0.0)
        stop = r["end"] + sign * stop_m
        n = int(round(abs(stop - b0) / step))
        path = [b0 + sign * step * k for k in range(1, n + 1)]
        poses = [{**r["base"], r["joint"]: float(a)} for a in path]
        res = eval_poses(R, poses)
        first, by, which = None, None, []
        for a, (con, hit, rng_out, _) in zip(path, res):
            if hit or rng_out:
                first = a
                by = "obb" if hit else "range"
                which = _pairs_named(R["boxes"], R["pairs"], hit) if hit else rng_out
                break
        hit_a = r["hit"]
        late = hit_a is not None and (first is None or sign * (first - hit_a) > 1e-9)
        out.append({"joint": r["joint"], "dir": r["dir"], "base": r["base"], "end": r["end"], "mjcf_hit": hit_a,
                    "mjcf_pairs": [p[2:] for p in r["pairs"]], "first_block": first, "by": by, "block_pairs": which,
                    "early_deg": None if (first is None or hit_a is None) else round(abs(hit_a - first), 3),
                    "in_range_block": first is not None and by == "obb", "late": late})
    return out


def needed_check(R):
    out = {}
    names = list(R["needed"])
    res = eval_poses(R, [R["needed"][n] for n in names])
    for n, (con, hit, rng_out, slack) in zip(names, res):
        out[n] = {"mjcf": _mjcf_named(R["m"], con), "blocked": _pairs_named(R["boxes"], R["pairs"], hit),
                  "range": rng_out, "slack_mm": None if not np.isfinite(slack) else round(float(slack), 2)}
    return out


def yaw_limits(P, R):
    """두 다리 요 차이 D = yaw_L − yaw_R(+ 발끝 바깥, − 발끝 안쪽)마다 처음 닿는 |D|(MJCF)와 감시가 막는 |D| — 영점·보행 자세."""
    ranges, fine = R["ranges"], P.collision_build.fine_step_deg
    lo, hi = ranges["l_hip_yaw"]
    walk = {k: v for k, v in dict(P.stage21_poses.walk_base).items() if "shoulder" not in k}
    out = {}
    for case, base in (("zero", {}), ("walk", walk)):
        for sgn, tag in ((1, "toe_out"), (-1, "toe_in")):
            first_c, first_b, first_5, pc, pb = None, None, None, [], []
            D = 0.0
            while D <= (hi - lo) + 1e-9 and (first_c is None or first_b is None or first_5 is None):
                poses = []
                for yl in np.arange(lo, hi + 1e-9, fine):
                    yr = yl - sgn * D
                    if lo - 1e-9 <= yr <= hi + 1e-9:
                        poses.append({**base, "l_hip_yaw": float(yl), "r_hip_yaw": float(yr)})
                res = eval_poses(R, poses)
                if first_c is None and any(c for c, *_ in res):
                    first_c = D
                    pc = sorted({p for c, *_ in res for p in _mjcf_named(R["m"], c)})
                if first_b is None and any(h for _, h, *_ in res):
                    first_b = D
                    pb = sorted({p for _, h, *_ in res for p in _pairs_named(R["boxes"], R["pairs"], h)})
                if first_5 is None and min(legs_distance(R, a) for a in poses) < float(P.self_collision.margin_mm):
                    first_5 = D
                D += fine
            out[f"{case}_{tag}"] = {"contact_diff": first_c, "true_5mm_diff": first_5, "block_diff": first_b,
                                    "contact_pairs": pc[:6], "block_pairs": pb[:6]}
    return out


def legs_distance(R, angles, cap=0.03):
    """두 다리 형상 사이 실제 가장 가까운 거리(mm, MJCF 형상, cap까지)."""
    m = R["m"]
    if "_legs" not in R:
        L = [g for g in range(m.ngeom) if m.geom_contype[g] and m.body(m.geom_bodyid[g]).name.startswith("l_")
             and sweep_limb(m.body(m.geom_bodyid[g]).name) == "l_leg"]
        Rr = [g for g in range(m.ngeom) if m.geom_contype[g] and m.body(m.geom_bodyid[g]).name.startswith("r_")
              and sweep_limb(m.body(m.geom_bodyid[g]).name) == "r_leg"]
        R["_legs"] = (L, Rr, mujoco.MjData(m))
    L, Rr, d = R["_legs"]
    ob.body_poses(m, d, angles)
    best = cap * MM_
    ft = np.zeros(6)
    for a in L:
        for b in Rr:
            if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] > best / MM_:
                continue
            best = min(best, mujoco.mj_geomDistance(m, d, a, b, cap, ft) * MM_)
    return best


def sweep_limb(link):
    from sim.scripts.sweep2 import limb
    return limb(link)


def deepest_squat(P, R):
    """발바닥 수평으로 가장 깊이 앉는 자세(1° 격자, 두 다리 같게, 몸통 똑바로): 고관절 피치 축 높이(발바닥에서).

    앉는 자세로 치려면 무게중심이 발 앞뒤 안(가장자리에서 squat_com_margin_mm 안쪽)에 와야 한다. MJCF 접촉 기준과
    감시 기준을 따로 낸다. 무게중심 조건 없이 가장 낮은 자세(다리를 앞으로 뻗은 자세)는 참고로만 적는다.
    """
    m = R["m"]
    d = mujoco.MjData(m)
    cb = P.collision_build
    spec = {"key": "sole_fine", "a": "l_hip_pitch", "b": "l_knee", "base": {}, "sole": True}
    va, vb, cells = map_poses(spec, R["ranges"], cb.fine_step_deg)
    cells = [c for c in cells if c[3]]
    sym = [{**ang, "r_hip_pitch": ang["l_hip_pitch"], "r_knee": ang["l_knee"], "r_ankle_pitch": ang["l_ankle_pitch"]}
           for _, _, ang, _ in cells]
    res = eval_poses(R, sym)
    foot, thigh, ankle = (m.body(n).id for n in ("l_foot", "l_thigh", "l_ankle_link"))
    sole_z = min((m.geom_pos[g][2] - m.geom_size[g][2 if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX else 1])
                 for g in range(m.ngeom) if m.geom_bodyid[g] == foot and m.geom_contype[g]) * MM_
    from cad.parts.leg import support_x
    sx0, sx1 = support_x(P)                                  # 평평하게 디디는 구간(평발 = 발 길이, 굴림 발판 = 가운데 평평한 구간)
    half = (sx1 - sx0) / 2
    lim = half - float(cb.squat_com_margin_mm)
    best = {"mjcf": None, "monitor": None, "kinematic": None}
    for (x, y, ang, _), pose, (con, hit, out, _) in zip(cells, sym, res):
        X, Q = ob.body_poses(m, d, pose)
        mujoco.mj_comPos(m, d)
        h = X[thigh][2] - (X[foot][2] + sole_z)
        com_x = d.subtree_com[1][0] * MM_ - (X[ankle][0] + (sx0 + sx1) / 2)
        row = {"hip_pitch": x, "knee": y, "ankle_pitch": ang["l_ankle_pitch"], "height": round(float(h), 1),
               "com_x_from_foot_center": round(float(com_x), 1), "pose": pose}
        balanced = abs(com_x) <= lim
        for key, ok in (("mjcf", not con and balanced), ("monitor", not hit and not out and balanced),
                        ("kinematic", not con)):
            if ok and (best[key] is None or h < best[key]["height"] - 1e-9):
                best[key] = row
    X, Q = ob.body_poses(m, d, {})
    return {"zero_height": round(float(X[thigh][2] - (X[foot][2] + sole_z)), 1), "com_limit_mm": lim, **best}


MM_ = 1000.0


# ------------------------------------------------------------------ 쓰기
def _r(v, nd=2):
    return [round(float(x), nd) for x in v]


def _obb_row(c, R, h):
    if np.allclose(R, np.eye(3)):
        ax, deg = -1, 0.0
    else:
        ax = int(np.argmax(np.isclose(np.diag(R), 1.0)))
        i, j = [n for n in range(3) if n != ax]
        deg = math.degrees(math.atan2(R[j, i], R[i, i]))
    return [*_r(c), *_r(h), ax, round(deg, 3)]


def chain(m):
    out = []
    for b in range(1, m.nbody):
        p = int(m.body_parentid[b])
        j = int(m.body_jntadr[b]) if m.body_jntnum[b] else -1
        hinge = j >= 0 and m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
        out.append({"link": m.body(b).name, "parent": m.body(p).name if p > 0 else None,
                    "joint": m.joint(j).name if hinge else None,
                    "axis": _r(m.jnt_axis[j], 3) if hinge else None,
                    "range_deg": _r(np.degrees(m.jnt_range[j]), 3) if hinge else None,
                    "origin_mm": _r(m.body_pos[b] * MM_, 3) if p > 0 else [0.0, 0.0, 0.0]})
    return out


def write_yaml(P, R):
    m, boxes = R["m"], R["boxes"]
    src = R["src_sha"]
    sha = src["sha256"]
    doc = {
        "about": "자기 충돌 감시 모델(SPEC v1.3 3장·6장). 자동 생성 — python -m sim.collision.build. 손으로 고치지 않는다.",
        "source": {"mjcf": str(XML.relative_to(ROOT)), "sha256": sha, "params_version": str(P.version),
                   **({"gait_poses": str(GAIT.relative_to(ROOT)), "gait_sha256": src["gait_sha256"]}
                      if "gait_sha256" in src else {})},
        "units": "mm, deg",
        "box_axes": "link",
        "fine_format": ("요소 = and 상자들의 공통 부분이면서 union 상자들의 합(union이 없으면 and 상자 하나). "
                        "상자 [cx, cy, cz, hx, hy, hz, 축(0 x·1 y·2 z, −1 안 돌림), 각도 deg] (링크 좌표 mm, 반 길이)"),
        "test": "SAT 15축, 상자마다 margin/2 부풀림. 겹치면 그 목표를 버리고 직전 목표를 유지, EVENT 9",
        "margin_mm": float(P.self_collision.margin_mm),
        "margin_min_mm": float(P.collision_build.margin_min_mm),
        "merge_tol_mm": float(P.collision_build.merge_tol_mm),
        "yaw_diff_max_deg": float(P.self_collision.yaw_diff_max),
        "chain": chain(m),
        "levels": "굵은 상자 쌍이 여유 안이면 그 쌍의 고운 상자 쌍을 본다. 고운 쌍 하나라도 여유 안이면 막는다",
        "boxes": [{"id": k, "link": o["link"], "part": o["part"], "c": _r(o["c"]), "h": _r(o["h"]),
                   "excess": round(float(o["excess"]), 2),
                   "fine": [{"geom": e["geom"], "and": [_obb_row(c, R, h) for c, R, h in e["and"]],
                             **({} if e["union"] is e["and"] else
                                {"union": [_obb_row(c, R, h) for c, R, h in e["union"]]})}
                            for e in o["fine"]]}
                  for k, o in enumerate(boxes)],
        "pairs": [[int(a), int(b), float(mg)] for (a, b), mg in zip(R["pairs"], R["margins"])],
    }
    txt = yaml.safe_dump(doc, allow_unicode=True, sort_keys=False, default_flow_style=None, width=140)
    OUT_YAML.write_text(txt, encoding="utf-8")
    return sha


def write_cases(R, sweeps, needed):
    """단계 4 C 헤더 시험용: 자세와 기대 판정."""
    cases = []
    for n, r in needed.items():
        cases.append({"name": n, "pose": R["needed"][n], "blocked": bool(r["blocked"] or r["range"])})
    # 단계 3 보행: 쌍의 여유를 마지막으로 정한 자세만(시험이 빠르게)
    last = sorted({v[-1] for v in R["reduced"].values() if v and v[-1].startswith("gait3_")})
    for n in last:
        cases.append({"name": n, "pose": {k: round(v, 2) for k, v in R["gait_needed"][n].items() if abs(v) > 1e-9},
                      "blocked": False})
    for s in sweeps:
        if s["first_block"] is None:
            continue
        sign = 1 if s["dir"] == "+" else -1
        for a, exp in ((s["first_block"] - sign * 1.0, False), (s["first_block"], True)):
            pose = {**s["base"], s["joint"]: float(a)}
            cases.append({"name": f"sweep {s['joint']} {s['dir']} {a:g}", "pose": pose, "blocked": exp})
    path = ROOT / "software" / "sim" / "collision" / "cases.yaml"
    path.write_text("# 자동 생성 — python -m sim.collision.build. 단계 4 펌웨어 판정 시험용(자세 deg, 나머지 관절 0)\n"
                    + yaml.safe_dump(cases, allow_unicode=True, sort_keys=False, default_flow_style=None, width=140),
                    encoding="utf-8")
    return len(cases)


# ------------------------------------------------------------------ 그림
COLORS = {"free": "#f1f0ec", "early": "#86b6ef", "blocked": "#eb6834", "late": "#0b0b0b", "na": "#d4d3cd"}
LABELS = {"free": "안 닿음·통과", "early": "안 닿음·감시가 막음(5 mm 여유)", "blocked": "닿음·감시가 막음",
          "late": "닿는데 감시가 통과(0이어야 함)", "na": "발목 범위 밖"}
JNAME = {"l_hip_pitch": "왼쪽 고관절 피치", "l_knee": "왼쪽 무릎", "l_hip_roll": "왼쪽 고관절 롤 (+ 바깥)",
         "r_hip_roll": "오른쪽 고관절 롤 (− 바깥)", "l_hip_yaw": "왼쪽 고관절 요 (+ 발끝 바깥)",
         "r_hip_yaw": "오른쪽 고관절 요 (− 발끝 바깥)", "l_shoulder_roll": "왼쪽 어깨 롤 (+ 바깥)",
         "l_shoulder_pitch": "왼쪽 어깨 피치 (− 앞으로)", "l_elbow": "왼쪽 팔꿈치 (− 안쪽)"}


def plot_maps(P, maps, extra, path):
    from cad import figures  # noqa: F401 — 한글 글꼴
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    n = len(maps)
    cols = 2
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(7.2 * cols, 5.6 * rows), squeeze=False)
    cmap = ListedColormap([COLORS[c] for c in CATS])
    step = P.collision_build.map_step_deg
    for ax, mp in zip(axes.ravel(), maps):
        va, vb = np.array(mp["va"]), np.array(mp["vb"])
        G = np.vectorize(CATS.index)(np.array(mp["grid"], object)).T
        ax.pcolormesh(np.r_[va - step / 2, va[-1] + step / 2], np.r_[vb - step / 2, vb[-1] + step / 2], G,
                      cmap=cmap, vmin=-0.5, vmax=len(CATS) - 0.5, edgecolors="#ffffff", linewidth=0.6)
        for jb, ia in np.argwhere(G == CATS.index("late")):
            ax.plot(va[ia], vb[jb], marker="x", color="#e34948", ms=6)
        ax.set_xlabel(JNAME.get(mp["a"], mp["a"]) + " (°)", fontsize=9)
        ax.set_ylabel(JNAME.get(mp["b"], mp["b"]) + " (°)", fontsize=9)
        c = mp["counts"]
        ax.set_title(f"{mp['title']}\n닿음 {c['blocked'] + c['late']} · 감시만 막음 {c['early']} · 늦게 막음 {c['late']}",
                     fontsize=10)
        ax.tick_params(labelsize=8)
        for s in ax.spines.values():
            s.set_visible(False)
        for mk in extra.get(mp["key"], []):
            if mk["kind"] == "line":
                ax.plot(mk["x"], mk["y"], ls="--", lw=1.2, color="#52514e")
                ax.text(mk["x"][-1], mk["y"][-1], " " + mk["label"], fontsize=8, color="#52514e", va="center")
            else:
                ax.plot(mk["x"], mk["y"], marker="*", ms=13, color="#0b0b0b", mec="#ffffff")
                ax.annotate(mk["label"], (mk["x"], mk["y"]), xytext=(6, 6), textcoords="offset points", fontsize=8)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    handles = [Patch(facecolor=COLORS[c], edgecolor="#a3a29c", label=LABELS[c]) for c in CATS]
    fig.legend(handles=handles, loc="lower center", ncol=3, fontsize=9, frameon=False)
    fig.suptitle(f"자기 충돌 접촉 지도 ({step:g}° 간격, 나머지 관절 0°) — MJCF 접촉 vs 감시 상자 판정", fontsize=13)
    fig.tight_layout(rect=(0, 0.05, 1, 0.97))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return path


# ------------------------------------------------------------------ 실행
def map_marks(P, R, squat):
    yd = float(P.self_collision.yaw_diff_max)
    lo, hi = R["ranges"]["l_hip_yaw"]
    line = lambda D: {"kind": "line", "x": [max(lo, lo + D), min(hi, hi + D)],
                      "y": [max(lo, lo + D) - D, min(hi, hi + D) - D], "label": f"차 {D:+g}°"}
    yaw = [line(yd), line(-yd)]
    marks = {"yaw_zero": yaw, "yaw_walk": yaw,
             "hiproll_shoulderroll": [{"kind": "line", "x": list(R["ranges"]["l_hip_roll"]), "y": [10, 10],
                                       "label": "보행 어깨 롤 10°"}]}
    if squat.get("monitor"):
        s = squat["monitor"]
        marks["hip_knee_sole"] = [{"kind": "star", "x": s["hip_pitch"], "y": s["knee"],
                                   "label": f"감시 기준 가장 깊이 {s['height']:.0f} mm"}]
    return marks


def main(fast=False):
    t0 = time.time()
    P = load()
    R = build(P, fast=fast, t0=t0)
    maps = [eval_map(R, sp, P.collision_build.map_step_deg) for sp in R["specs"]]
    for mp in maps:
        _log(t0, f"지도 {mp['key']}: {mp['counts']}")
    sweeps = sweep_cases(P, R)
    late_sw = [s for s in sweeps if s["late"]]
    _log(t0, f"단계 2 처음 닿음 시험 {len(sweeps)}줄, 늦게 막음 {len(late_sw)}")
    needed = needed_check(R)
    _log(t0, "꼭 써야 하는 자세: " + ", ".join(f"{k}={'막힘' if (v['blocked'] or v['range']) else '통과'}"
                                          for k, v in needed.items()))
    yaw = yaw_limits(P, R)
    _log(t0, f"요 차이 {yaw}")
    squat = deepest_squat(P, R)
    _log(t0, f"가장 깊이 앉기 {({k: (v if not isinstance(v, dict) else {kk: vv for kk, vv in v.items() if kk != 'pose'}) for k, v in squat.items()})}")
    sha = write_yaml(P, R)
    n_cases = write_cases(R, sweeps, needed)
    fig = plot_maps(P, maps, map_marks(P, R, squat), FIG / "collision_maps.png")
    boxes = R["boxes"]
    per_link = {}
    for o in boxes:
        per_link[o["link"]] = per_link.get(o["link"], 0) + 1
    rep = {"shapes": len(R["shapes"]), "boxes": len(boxes), "per_link": per_link, "candidates": R["cand"],
           "pairs": len(R["pairs"]), "samples": R["samples"], "validation": R["val"], "timing": R["timing"],
           "margins": {"default": float(P.self_collision.margin_mm),
                       "reduced": {f"{boxes[R['pairs'][k][0]]['part']}–{boxes[R['pairs'][k][1]]['part']}":
                                   {"margin": float(R["margins"][k]), "poses": v} for k, v in R["reduced"].items()},
                       "stuck": {n: _pairs_named(boxes, R["pairs"], ks) for n, ks in R["stuck"].items()}},
           "excess_max": round(max(o["excess"] for o in boxes), 2),
           "excess_true_max": round(max(o["excess_true"] for o in boxes), 2),
           "maps": [{k: v for k, v in mp.items() if k != "grid"} for mp in maps], "maps_grid": maps,
           "sweeps": sweeps, "needed": needed, "yaw": yaw,
           "squat": {k: (v if not isinstance(v, dict) else {kk: vv for kk, vv in v.items() if kk != "pose"})
                     for k, v in squat.items()},
           "sha256": sha, "cases": n_cases, "fig": str(fig.relative_to(ROOT)), "fast": fast, "gait3": R["gait"]}
    REP.parent.mkdir(parents=True, exist_ok=True)
    REP.write_text(json.dumps(rep, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    _log(t0, f"끝: {OUT_YAML.relative_to(ROOT)}, {fig.relative_to(ROOT)}, {REP.relative_to(ROOT)}")
    return rep


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--fast", action="store_true")
    main(ap.parse_args().fast)
