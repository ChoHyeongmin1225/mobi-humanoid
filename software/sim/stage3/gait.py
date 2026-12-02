"""단계 3 개방 루프 보행(SPEC 10장): 걸음 계획 → ZMP 기준 → LIPM 미리보기 제어(Kajita 2003)로 무게중심 → 골반 →
발 궤적 → 다리 역운동학(sim.ik, 축 거리 포함). IMU 균형 보정은 sim.stage3.scenarios가 발목에 더한다.

좌표: 바닥 위 세계 좌표(m), x 앞, y 왼쪽. 발 자리 = 발바닥 가운데.
"""
from __future__ import annotations

import math

import numpy as np
import scipy.linalg

from cad.params import load
from sim import ik

GRAV = 9.81


def preview_gains(dt: float, zc: float, n: int, q: float = 1.0, r: float = 1e-6):
    """카트-테이블 모델 미리보기 제어 이득(Katayama): (K_i, K_x, G_p[n])."""
    A = np.array([[1, dt, dt * dt / 2], [0, 1, dt], [0, 0, 1]])
    B = np.array([[dt ** 3 / 6], [dt * dt / 2], [dt]])
    C = np.array([[1, 0, -zc / GRAV]])
    A1 = np.block([[np.eye(1), C @ A], [np.zeros((3, 1)), A]])
    B1 = np.vstack([C @ B, B])
    Q = np.zeros((4, 4))
    Q[0, 0] = q
    Pm = scipy.linalg.solve_discrete_are(A1, B1, Q, np.array([[r]]))
    S = (r + B1.T @ Pm @ B1)
    K = np.linalg.solve(S, B1.T @ Pm @ A1)
    Ki, Kx = K[0, 0], K[0, 1:]
    Ac = A1 - B1 @ K
    X = -Ac.T @ Pm @ np.array([[1], [0], [0], [0]])
    G = np.zeros(n)
    G[0] = -Ki
    for k in range(1, n):
        G[k] = (np.linalg.solve(S, B1.T @ X))[0, 0]
        X = Ac.T @ X
    return Ki, Kx, G, A, B, C


def com_from_zmp(zmp: np.ndarray, dt: float, zc: float, preview_s: float, x0=None):
    """ZMP 기준(시간 × 2) → 무게중심 위치·속도(시간 × 2)."""
    n = int(round(preview_s / dt))
    Ki, Kx, G, A, B, C = preview_gains(dt, zc, n)
    T = len(zmp)
    ref = np.vstack([zmp, np.repeat(zmp[-1:], n, axis=0)])
    out = np.zeros((T, 2))
    vel = np.zeros((T, 2))
    for ax in range(2):
        x = np.array([zmp[0, ax] if x0 is None else x0[ax], 0.0, 0.0])
        e = 0.0
        for k in range(T):
            p = float((C @ x)[0])
            e += p - ref[k, ax]
            u = -Ki * e - Kx @ x - G @ ref[k + 1:k + 1 + n, ax]
            x = A @ x + B[:, 0] * u
            out[k, ax] = x[0]
            vel[k, ax] = x[1]
    return out, vel


class Footstep:
    def __init__(self, side, x, y, yaw):
        self.side, self.x, self.y, self.yaw = side, float(x), float(y), float(yaw)

    def pos(self):
        return np.array([self.x, self.y])


def plan(P, n_steps: int, vx=0.0, vy=0.0, wz_deg=0.0, first="l", step_s=None):
    """걸음 계획(세계, m, 발목 점 — ZMP 기준도 발목 점이라 다리가 앞뒤로 대칭): 시작 두 발 + 걸음 n개 + 마지막에 두 발을
    나란히 하는 한 걸음. 한 걸음 = 한 발을 옮김. vx·vy는 m/s(몸 좌표), wz는 걸음마다 회전(deg).
    옆걸음: 가는 쪽 발이 2·vy·T 벌리고(폭 = 고관절 간격 + 2·vy·T) 다른 발이 따라 붙는다(폭 = 고관절 간격). 발 사이가 기본보다
    좁아지는 때가 없다."""
    g = P.stage3.gait
    T = g.step_s if step_s is None else step_s
    fy = P.leg.hip_spacing / 2 / 1000            # 발목 점(발바닥 가운데는 sole_offset만큼 앞·바깥)
    steps = [Footstep("l", 0, fy, 0), Footstep("r", 0, -fy, 0)]
    lead = None
    side = first
    if vy:
        lead = "l" if vy > 0 else "r"
        side = lead
    body = np.array([0.0, 0.0])
    yaw = 0.0

    def place(side, body, yaw):
        lat = np.array([-math.sin(yaw), math.cos(yaw)])
        return Footstep(side, *(body + lat * (fy if side == "l" else -fy)), yaw)

    for i in range(n_steps):
        yaw += math.radians(wz_deg)
        fwd = np.array([math.cos(yaw), math.sin(yaw)])
        lat = np.array([-math.sin(yaw), math.cos(yaw)])
        body = body + fwd * vx * T
        if lead is not None and side == lead:
            body = body + lat * (vy * 2 * T)
        steps.append(place(side, body, yaw))
        side = "r" if side == "l" else "l"
    steps.append(place(side, body, yaw))          # 마지막에 두 발을 나란히
    return steps


def trajectory(P, steps, dt: float, settle_s: float = 0.6, zc: float = 0.21, step_s=None, sway: float = 1.0):
    """걸음 계획 → 시간마다 무게중심 xy, 발 자세 {l, r}: (x, y, z, yaw), 단계 이름.

    ZMP 기준: 처음 두 발 가운데 → 걸음마다 두 발 지지(Td) 동안 다음 디딤 발 가운데로 옮기고, 한 발 지지(Ts) 동안 그 발 가운데.
    sway(단계 3.1): ZMP의 옆(몸 좌표) 성분을 그 구간 두 발 가운데에서 sway배로 — 1보다 크면 디딤 발 바깥(발바닥 가운데)쪽,
    작으면 안쪽으로 옮겨 옆 흔들림 크기를 바꾼다.
    끝에 두 발 가운데로 돌아온다. 흔드는 발: 수평은 (1 − cos πa)/2, 높이는 h·(1 − cos 2πa)/2(닿을 때 속도 0).
    """
    g = P.stage3.gait
    T = g.step_s if step_s is None else step_s
    Td = T * g.double_ratio
    h = g.step_height / 1000
    feet = {"l": steps[0], "r": steps[1]}
    segs = []                      # (t0, t1, kind, data)
    z = (feet["l"].pos() + feet["r"].pos()) / 2
    t = settle_s
    segs.append((0.0, t, "hold", {"zmp": z, "feet": dict(feet)}))
    for st in steps[2:]:
        stance = "r" if st.side == "l" else "l"
        z_next = feet[stance].pos()
        segs.append((t, t + Td, "ds", {"z0": z, "z1": z_next, "feet": dict(feet)}))
        segs.append((t + Td, t + T, "ss", {"zmp": z_next, "stance": stance, "swing": st.side, "fr": feet[st.side],
                                            "to": st, "feet": dict(feet)}))
        feet = dict(feet)
        feet[st.side] = st
        z = z_next
        t += T
    mid = (feet["l"].pos() + feet["r"].pos()) / 2
    segs.append((t, t + Td, "ds", {"z0": z, "z1": mid, "feet": dict(feet)}))
    segs.append((t + Td, t + Td + settle_s, "hold", {"zmp": mid, "feet": dict(feet)}))
    t_end = t + Td + settle_s
    N = int(round(t_end / dt))
    zmp = np.zeros((N, 2))
    foot = {s: np.zeros((N, 4)) for s in ("l", "r")}
    phase = np.empty(N, dtype=object)
    si = 0
    for k in range(N):
        tk = k * dt
        while si < len(segs) - 1 and tk >= segs[si][1]:
            si += 1
        t0, t1, kind, dd = segs[si]
        fe = dd["feet"]
        for s in ("l", "r"):
            foot[s][k] = [*fe[s].pos(), 0.0, fe[s].yaw]
        if kind == "hold":
            zmp[k] = dd["zmp"]
            phase[k] = "ds"
        elif kind == "ds":
            a = min(1.0, max(0.0, (tk - t0) / (t1 - t0)))
            zmp[k] = (1 - a) * dd["z0"] + a * dd["z1"]
            phase[k] = "ds"
        else:
            zmp[k] = dd["zmp"]
            phase[k] = "ss_" + dd["stance"]
        if sway != 1.0:
            mid = (fe["l"].pos() + fe["r"].pos()) / 2
            yw = 0.5 * (fe["l"].yaw + fe["r"].yaw)
            nl = np.array([-math.sin(yw), math.cos(yw)])
            zmp[k] = zmp[k] + (sway - 1.0) * float(np.dot(zmp[k] - mid, nl)) * nl
        if kind == "ss":
            a = min(1.0, max(0.0, (tk - t0) / (t1 - t0)))
            sm = 0.5 - 0.5 * math.cos(math.pi * a)
            p = (1 - sm) * dd["fr"].pos() + sm * dd["to"].pos()
            yw = (1 - sm) * dd["fr"].yaw + sm * dd["to"].yaw
            foot[dd["swing"]][k] = [p[0], p[1], h * (0.5 - 0.5 * math.cos(2 * math.pi * a)), yw]   # 들고 놓을 때 속도 0
    com, vel = com_from_zmp(zmp, dt, zc, g.preview_s)
    a, b = steps[-2], steps[-1]
    turn = bool(math.isclose(a.x + b.x, 0.0, abs_tol=1e-12) and math.isclose(a.y + b.y, 0.0, abs_tol=1e-12)
                and not math.isclose(b.yaw, 0.0, abs_tol=1e-12))    # 몸이 제자리에서 돌기만 함(앞뒤 추정 유지 — SPEC v1.9 10장)
    return {"t": np.arange(N) * dt, "zmp": zmp, "com": com, "com_vel": vel, "foot": foot, "phase": phase, "zc": zc,
            "turn_in_place": turn}


def leg_targets(P, G, pelvis_xyz, pelvis_yaw, pelvis_roll, ankle_xyz, foot_yaw):
    """세계 발목 점(바닥 높이 기준, 발바닥이 그 높이) + 발 yaw → 골반 좌표 발바닥 가운데 → 관절(deg)."""
    R_p = ik.Rz(pelvis_yaw) @ ik.Rx(pelvis_roll)
    R_w = ik.Rz(foot_yaw)
    sole_w = np.asarray(ankle_xyz) + R_w @ np.array([G["sole"][0], G["sole"][1], 0.0]) / 1000.0
    sole = R_p.T @ (sole_w - np.asarray(pelvis_xyz)) * 1000.0
    R_f = R_p.T @ R_w
    return ik.ik_sole(G, sole, R_f)
