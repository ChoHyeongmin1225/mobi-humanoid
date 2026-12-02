"""좌우 거울상 규칙(torch·mjlab 없이 — 학습의 대칭 증강 symmetry.py와 설계 환경의 테스트가 같이 쓴다).

로봇을 앞뒤-위아래 평면(y = 0)에 비춘 상태의 관측·행동은, 원래 관측·행동의 칸을 바꿔 놓고 부호를 뒤집은 것이다:
    거울상[i] = sign[i] × 원래[perm[i]]
- 관절: 왼쪽 ↔ 오른쪽. 축이 y인 관절(피치·무릎)은 부호 그대로, x(롤)·z(요)는 부호 반대(좌우 관절이 같은 축을 쓴다 — CLAUDE.md 좌표계).
- 방향 벡터(속도·중력 방향·힘): y 성분만 반대. 회전 벡터(각속도·IMU 치우침): x·z 성분이 반대.
- 명령 (vx, vy, ωz) → (vx, −vy, −ωz). 걸음 위상은 반 주기 밀린다 → (sin, cos) 둘 다 반대.
- 포획점에서 두 발까지 (왼 x, 왼 y, 오른 x, 오른 y) → (오른 x, −오른 y, 왼 x, −왼 y).

첫 묶음들의 정책은 좌우가 달랐다: 발끝 9°·22°, 몸통을 3° 기울인 채 걷기, 한 발만 모서리로 딛기(2026-11-15). 거울상 표본을 같이 배우면 정책이 좌우 대칭이 된다.
"""
from __future__ import annotations

POLAR = [1, -1, 1]            # 방향 벡터 (x, y, z)
AXIAL = [-1, 1, -1]           # 회전 벡터


def joint_map(joints) -> tuple:
    """관절 목록의 (perm, sign): 거울상[i] = sign[i] × 원래[perm[i]]."""
    joints = list(joints)
    perm, sign = [], []
    for j in joints:
        other = ("r_" if j[:2] == "l_" else "l_") + j[2:] if j[:2] in ("l_", "r_") else j
        perm.append(joints.index(other))
        sign.append(-1 if any(k in j for k in ("roll", "yaw", "elbow", "neck_pan")) else 1)   # 축이 x·z인 관절(테스트가 모델의 축과 대조한다)
    return perm, sign


def term_map(name: str, dim: int, joints) -> tuple:
    """관측 항 하나의 (perm, sign). joints = 정책 관절(관측·행동의 관절 순서)."""
    nj = len(joints)
    jp, js = joint_map(joints)
    ident = list(range(dim))
    if name == "gyro":
        out = ident, AXIAL
    elif name in ("gravity", "base_lin_vel"):
        out = ident, POLAR
    elif name in ("joint_pos", "joint_vel"):
        out = jp, js
    elif name in ("action", "action_prev"):                 # 관절 목표 + 그 뒤 칸(걸음 주기 조절)은 그대로
        out = jp + list(range(nj, dim)), js + [1] * (dim - nj)
    elif name == "command":
        out = ident, [1, -1, -1]
    elif name == "phase":
        out = ident, [-1, -1]
    elif name == "capture":
        out = [2, 3, 0, 1], [1, -1, 1, -1]
    elif name == "com_vel":
        out = ident, [1, -1]
    elif name == "foot_contact":
        out = [1, 0], [1, 1]
    elif name == "foot_force":                              # 발마다 (x, y, z), 몸통이 보는 쪽 기준 — 왼발·오른발
        out = [3, 4, 5, 0, 1, 2], POLAR + POLAR
    elif name == "servo":                                   # 벌마다 한 값(좌우 같음)
        out = ident, [1] * dim
    elif name == "world":                                   # 발 마찰, 몸통 질량 비, 자이로 치우침 3, 기울기 치우침 2(x, y)
        out = ident, [1, 1] + AXIAL + AXIAL[:2]
    else:
        raise KeyError(f"거울상 규칙이 없는 관측 항: {name}")
    perm, sign = out
    assert len(perm) == dim and len(sign) == dim, (name, dim, len(perm), len(sign))
    return list(perm), list(sign)


def group_map(terms, joints) -> tuple:
    """관측 묶음(항을 이어 붙인 것)의 (perm, sign). terms = [(이름, 칸 수), ...] 이어 붙인 순서대로."""
    perm, sign, off = [], [], 0
    for name, dim in terms:
        p, s = term_map(name, int(dim), joints)
        perm += [off + k for k in p]
        sign += s
        off += int(dim)
    return perm, sign


def action_map(joints, dim: int) -> tuple:
    return term_map("action", dim, joints)
