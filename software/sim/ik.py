"""다리 정·역운동학(SPEC 3장·10장, 단계 2.1 E). 축 거리는 params leg.axis_offsets.

관절 순서(골반 → 발): 요(z) → 롤(x) → 피치(y) → 무릎(y) → 발목 피치(y) → 발목 롤(x). 부호는 SPEC 3장 오른손 법칙.

- 요 축과 롤 축은 만난다(H_r: 롤 축 높이, 고관절 간격 위치). 피치 축은 롤 축보다 7 아래(roll_pitch).
- 피치·무릎·발목 피치 축은 나란하고(평면 2링크), 발목 피치·롤 축은 만난다(A: 발목 점).

역운동학(닫힌 식, 반복 없음): 발 자세(발목 점 A, 발 회전 R_f)가 주어지면
1. 피치 축 방향 e_y는 발목 롤 축(발 x축 R_f[:,0])과도, (H_r − A)와도 수직이다(평면 사슬이 e_y에 수직이고 롤–피치
   거리는 e_y에 수직인 방향이라). → e_y = 정규화(R_f[:,0] × (H_r − A)).
2. e_y = Rz(ψ)Rx(φ)ŷ = (−sinψ cosφ, cosψ cosφ, sinφ) → 롤 φ, 요 ψ.
3. 피치 점 H_p = H_r + Rz(ψ)Rx(φ)·roll_pitch → 평면 2링크(허벅지·정강이)로 무릎·고관절 피치.
4. (Rz Rx Ry(합))ᵀ R_f = Rx(발목 롤) → 발목 피치 = 합 − 고관절 − 무릎, 발목 롤.
OpenCR에서는 atan2 5번, acos 1번, sqrt 몇 번이라 수 µs다(수치 반복 없음).
"""
from __future__ import annotations

import math

import numpy as np

from cad.params import load

JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def geometry(P=None, side="l") -> dict:
    """base_link(좌우 고관절 피치 축 가운데) 기준 다리 치수(mm). side: l / r."""
    P = P or load()
    ao = P.leg.axis_offsets
    sy = 1 if side == "l" else -1
    hy = P.leg.hip_spacing / 2 * sy
    rp = np.array(ao.roll_pitch, float)
    if any(abs(float(v)) > 1e-9 for v in list(ao.yaw_roll) + list(ao.ankle_pitch_roll)):
        raise ValueError("닫힌 식은 요–롤, 발목 피치–롤 축이 만나야 한다(axis_offsets 0). 아니면 수치 해법으로 바꾼다")
    return {
        "H_r": np.array([0.0, hy, 0.0]) - rp,                 # 피치 축 점(0, hy, 0)에서 롤 축 점으로
        "roll_pitch": rp,
        "thigh": -float(ao.pitch_knee[2]),
        "shin": -float(ao.knee_ankle_pitch[2]),
        "ankle_roll": np.array(ao.ankle_pitch_roll, float),
        "sole": np.array([ao.ankle_roll_sole[0], ao.ankle_roll_sole[1] * sy, ao.ankle_roll_sole[2]], float),
    }


def fk(G, q) -> dict:
    """q(deg, JOINTS 순서) → 발목 점 A, 발 회전 R_f, 발바닥 가운데."""
    y, r, p, k, ap, ar = np.radians(q)
    R1 = Rz(y) @ Rx(r)
    Hp = G["H_r"] + R1 @ G["roll_pitch"]
    R2 = R1 @ Ry(p)
    K = Hp + R2 @ np.array([0, 0, -G["thigh"]])
    R3 = R2 @ Ry(k)
    A = K + R3 @ np.array([0, 0, -G["shin"]])
    Rf = R3 @ Ry(ap) @ Rx(ar)
    return {"A": A, "R_f": Rf, "sole": A + Rf @ G["sole"], "H_p": Hp, "K": K}


def ik(G, A, R_f) -> np.ndarray:
    """발목 점 A(mm)·발 회전 R_f → q(deg). 닿지 못하면 ValueError."""
    ex = R_f[:, 0]
    w = G["H_r"] - A
    ey = np.cross(ex, w)
    n = np.linalg.norm(ey)
    if n < 1e-9:
        raise ValueError("발 x축이 고관절을 가리킨다(특이 자세)")
    ey /= n
    if ey[1] < 0:
        ey = -ey
    roll = math.asin(max(-1.0, min(1.0, ey[2])))
    yaw = math.atan2(-ey[0], ey[1])
    R1 = Rz(yaw) @ Rx(roll)
    Hp = G["H_r"] + R1 @ G["roll_pitch"]
    v = R1.T @ (A - Hp)                      # 롤 링크 좌표: y ≈ 0
    L1, L2 = G["thigh"], G["shin"]
    D2 = v[0] ** 2 + v[2] ** 2
    c = (D2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if c > 1 + 1e-9 or c < -1 - 1e-9:
        raise ValueError("발목 점이 닿지 않는다")
    knee = math.acos(max(-1.0, min(1.0, c)))  # 무릎은 뒤로만(+)
    # 허벅지 방향: Ry(p)(0,0,-1) = (−sin p, 0, −cos p). 정강이를 더한 끝 = v
    a = math.atan2(-v[0], -v[2])              # 고관절 → 발목 방향 각
    b = math.atan2(L2 * math.sin(knee), L1 + L2 * math.cos(knee))
    pitch = a - b
    R3 = R1 @ Ry(pitch + knee)
    Rr = R3.T @ R_f                           # = Ry(ap) Rx(ar)
    ap = math.atan2(-Rr[2, 0], Rr[0, 0])
    ar = math.atan2(-Rr[1, 2], Rr[1, 1])
    return np.degrees([yaw, roll, pitch, knee, ap, ar])


def ik_sole(G, sole, R_f) -> np.ndarray:
    """발바닥 가운데 위치·발 회전 → q(deg)."""
    return ik(G, np.asarray(sole, float) - R_f @ G["sole"], R_f)


def offsets_from_cad(P=None) -> dict:
    """CAD 프레임(cad.assemblies.robot)에서 읽은 축 거리 — params leg.axis_offsets와 같아야 한다(시험)."""
    from cad.assemblies import robot as rb
    P = P or load()
    F = rb.frames(P)
    return {
        "yaw_roll": [0.0, 0.0, 0.0],                          # 요 축(x = 0, y = hy)이 롤 축(y = hy, z = z_roll)을 지난다
        "roll_pitch": [0.0, 0.0, -float(F["z_roll"])],
        "pitch_knee": [0.0, 0.0, float(F["knee"])],
        "knee_ankle_pitch": [0.0, 0.0, float(F["ankle"] - F["knee"])],
        "ankle_pitch_roll": [0.0, 0.0, 0.0],                  # 발목 롤 축(y = hy, z = ankle)이 발목 피치 축을 지난다
        "ankle_roll_sole": [float(P.foot.offset_fwd), float(P.foot.offset_out), float(F["sole"] - F["ankle"])],
    }
