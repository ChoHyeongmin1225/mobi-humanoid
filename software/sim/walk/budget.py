"""속도 예산(보행 연구 W0): 걸음 방식마다 '서보의 속도-토크 직선 안에서 낼 수 있는 가장 빠른 걸음'을 1호기 MJCF의 기구학·질량으로 계산한다.

문서의 1차 모델(평면 다리 + 데이터시트 직선 + 코사인 궤적)을 MJCF로 다시 계산하는 것이다. 시뮬을 돌리지 않고, 걸음 한 주기의 기준 동작을
만들어 관절마다 필요한 속도 ω와 토크 τ를 낸 뒤 |ω|/ω₀ + |τ|/스톨 ≤ 1(판정 전압)인지 본다.

기준 동작(한 걸음 = 시간 T = 걸음 길이 s ÷ 속도 v, 처음 d·T는 양발 지지):
1. 압력 중심 일정 p(t): 발마다 제 압력 중심(발목 기준 앞뒤 m)이 평평할 때는 a0 → a1로 가고, 구를 때는 닿는 점(굴림 점 + 호 반지름 × 기운 각)
   이다. 양발 지지 동안에는 두 발의 값을 하중 비(뒷발 1 → 0)로 섞는다. 옆은 디딘 발의 y_cop(가운데 선에서).
2. 무게중심: 선형 도립 진자 ẍ = ω²(x − p)의 주기 해 = p를 ω²/(ω² + Ω²)로 거른 것. 포획점 ξ = x + ẋ/ω.
3. 발: 평발(crouch·flat)은 늘 바닥에 평평. 굴림(roll)은 뒤꿈치 굴림 점으로 닿아(발끝을 beta_hs 든 채) 양발 지지 끝에 평평해지고,
   t_ho부터 앞꿈치 굴림 점을 축으로 뒤꿈치를 들어 beta_to에서 떠난다. 굴림 점은 발목 기준 x_heel·x_toe, 호 반지름 r_heel·r_toe(0이면 모서리).
   휘두르는 발: 떠난 자세 → 닿을 자세를 코사인(또는 사다리꼴)으로 잇고, 가운데에서 가장 낮은 발 점이 바닥에서 c만큼 뜨게 든다.
4. 골반 높이: crouch는 일정(서기 무릎 knee에 해당). flat·roll은 무릎 각을 먼저 정하고 거기서 높이를 낸다.
   - 한발 지지: 디딘 다리 무릎이 phi(처음 load·T 동안은 뒷발이 떠난 순간의 각에서 phi까지 편다). 휘두르는 다리가 닿는 높이는 넘지 않는다.
   - 닿는 순간: 디딘 다리(무릎 phi)가 정한 높이. 그 높이가 앞다리(무릎 phi)가 닿기에 너무 높으면, 닿기 전 pre·T 동안 디딘 무릎을 굽혀 내려온다.
   - 양발 지지: 뒷다리(무릎 phi)의 높이에서 dip_mm·(지난 비율)²만큼 내려온다 — 뒷무릎이 빠르기 0에서 풀리게. 앞다리가 닿는 높이는 넘지 않는다.
   (높이를 먼저 정하고 무릎을 푸는 방식은 버렸다: 거의 편 다리는 길이 1 mm에 무릎 20°(5°일 때)가 걸려 있어, 높이 0.2 mm 흔들림이 무릎 6°가 되고
   다리 길이가 초당 18 mm만 바뀌어도 무릎이 서보 무부하 속도를 넘는다. 그래서 무릎은 다리 길이가 멈춰 있을 때만 펴 둘 수 있다.)
5. 다리 역운동학(sim.ik) → 골반을 고쳐 전신 무게중심이 2와 같게 → 관절각 q(t). 속도는 주기 차분, 토크는 mj_inverse에서 발 반력을 뺀 값.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import mujoco
import numpy as np

from cad import ROOT
from sim import ik, walk
from sim.stage3.scenarios import LEG, stand_pose
from sim.stage3.servo import current_limit_nm, servo_params

GRAV = 9.81
SIDES = ("l", "r")


@dataclass
class Gait:
    kind: str = "crouch"            # crouch(웅크린 걸음) | flat(편 무릎·평발) | roll(편 무릎·굴림 발)
    v: float = 0.10                 # m/s
    s: float = 0.05                 # 걸음 길이 m
    d: float = 0.1                  # 양발 지지 ÷ 걸음 시간
    c: float = 0.006                # 휘두르는 발 여유 m
    knee: float = 40.0              # crouch 서기 무릎(deg) — 골반 높이
    phi: float = 5.0                # flat·roll 디딘 다리 무릎 최소(deg)
    a0: float = 0.0                 # 압력 중심 범위(발목 기준 앞뒤 m). roll이면 굴림 점(x_heel, x_toe)을 쓴다
    a1: float = 0.0
    y_cop: float | None = None      # 옆 압력 중심(가운데 선에서 m). 없으면 발목(고관절 간격의 절반)
    beta_hs: float = 0.0            # 닿을 때 발끝 든 각(deg)
    beta_to: float = 0.0            # 떠날 때 뒤꿈치 든 각(deg)
    t_ho: float = 0.7               # 뒤꿈치 들기 시작(한발 지지 구간의 비율)
    x_heel: float = -0.038          # 뒤꿈치 굴림 점(발목 기준 m) — 지금 발판 뒤 끝
    x_toe: float = 0.062            # 앞꿈치 굴림 점 — 지금 발판 앞 끝
    r_heel: float = 0.0             # 굴림 호 반지름 m(0 = 모서리)
    r_toe: float = 0.0
    swing: str = "cos"              # 휘두르기 보간: cos | trap
    load: float = 0.4               # 닿은 뒤 앞무릎을 phi까지 펴는 시간 ÷ T
    pre: float = 0.3                # 닿기 전 디딘 무릎을 굽혀 내려오는 시간 ÷ T(앞다리가 닿지 못할 때만)
    dip_mm: float = 3.0             # 양발 지지 끝에 뒷다리(무릎 phi) 높이보다 내려와 있는 양(mm) — 뒷무릎을 미리 굽힌다
    n: int = 64                     # 한 걸음 표본 수

    @property
    def T(self) -> float:
        return self.s / self.v


def _ry2(b):
    c, s = math.cos(b), math.sin(b)
    return np.array([[c, s], [-s, c]])                  # 발 좌표 (x, z) → 세계 (x, z): y축 회전(발끝 내림 +)


def rocker(X, beta, x_p, R, h):
    """발이 굴림 점(발 좌표 x_p, 호 반지름 R)으로 구를 때 발목 (x, z). X = 평평할 때 발목 x, h = 발목 높이."""
    cf = np.array([x_p, -h + R])
    cw = np.array([X + x_p + R * beta, R])
    a = cw - _ry2(beta) @ cf
    return float(a[0]), float(a[1])


def _blend(a, kind):
    a = np.clip(a, 0.0, 1.0)
    if kind == "trap":                                    # 앞뒤 20%에서 부드럽게 빨라지고 느려지는 사다리꼴 속도
        r = 0.2
        vmax = 1.0 / (1.0 - r)
        return np.where(a < r, vmax * a * a / (2 * r), np.where(a > 1 - r, 1.0 - vmax * (1 - a) ** 2 / (2 * r), vmax * (a - r / 2)))
    return 0.5 - 0.5 * np.cos(math.pi * a)


def _periodic_filter(p, period, om):
    """주기 신호 p → 선형 도립 진자 해 x와 ẋ(주기 미분)."""
    n = len(p)
    W = 2 * math.pi * np.fft.fftfreq(n, d=period / n)
    Pf = np.fft.fft(p)
    Xf = Pf * om * om / (om * om + W * W)
    return np.fft.ifft(Xf).real, np.fft.ifft(1j * W * Xf).real


def _periodic_smooth(z, period, sigma):
    if sigma <= 0:
        return z.copy()
    n = len(z)
    W = 2 * math.pi * np.fft.fftfreq(n, d=period / n)
    return np.fft.ifft(np.fft.fft(z) * np.exp(-0.5 * (W * sigma) ** 2)).real


class Model:
    """이름값 MJCF(접촉·마찰 손실 끔) + 다리 치수 + 서보 구성별 한계."""

    def __init__(self, P=None, variant: str | None = None):
        self.P = P = P or walk.robot_params()
        C = walk.cfg()
        variant = variant or P.stage3.options[C["robot"]["option"]].variant
        m = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{variant}.xml"))
        m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT) | int(mujoco.mjtDisableBit.mjDSBL_FRICTIONLOSS)
        self.m, self.d = m, mujoco.MjData(m)
        self.G = {s: ik.geometry(P, s) for s in SIDES}
        self.joints = [m.actuator(i).name for i in range(m.nu)]
        self.qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in self.joints])
        self.vadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in self.joints])
        self.leg_cols = {s: [self.joints.index(f"{s}_{j}") for j in LEG] for s in SIDES}
        self.foot = {s: m.body(f"{s}_foot").id for s in SIDES}
        self.root = m.body("base_link").id
        self.mass = float(m.body_subtreemass[self.root])
        self.h = P.leg.ankle_pitch_height / 1000.0
        self.hy = P.leg.hip_spacing / 2 / 1000.0
        self.rp = float(P.leg.hip_roll_pitch_dz)
        self.L1, self.L2 = float(P.leg.thigh), float(P.leg.shin)
        self.arms = {k: v for k, v in stand_pose(P).items() if "shoulder" in k or "elbow" in k}
        self.sole = (-(P.foot.size[0] / 2 - P.foot.offset_fwd) / 1000.0, (P.foot.size[0] / 2 + P.foot.offset_fwd) / 1000.0)   # 발판 뒤·앞 끝
        self.lo = np.array([P.joint_ranges[j][0] for j in self.joints], float)
        self.hi = np.array([P.joint_ranges[j][1] for j in self.joints], float)
        self.volts = float(C["robot"]["volts"])
        self._limits = {}

    # ---- 자세
    def stand_height(self, knee_deg: float) -> tuple:
        """서기 무릎 knee에서 (골반(피치 축) 높이 m, 골반 → 무게중심 수평 거리, 무게중심 높이)."""
        st = stand_pose(self.P, knee_deg)
        # 골반 높이는 발바닥 수평 기준(sim.stage3.scenarios.Walker와 같이 — 서기 자세의 발목 숙임 stance.stand_lean_deg는 빼고 푼다)
        f = ik.fk(self.G["l"], [0, 0, st["l_hip_pitch"], st["l_knee"], -(st["l_hip_pitch"] + st["l_knee"]), 0])
        z = -f["sole"][2] / 1000.0
        c = self.com(np.array([0.0, 0.0, z]), st)
        return z, c[:2].copy(), float(c[2])

    def set_q(self, pelvis, joints_deg: dict):
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[:3] = pelvis
        for j, v in joints_deg.items():
            d.qpos[self.m.jnt_qposadr[self.m.joint(j).id]] = math.radians(v)
        return d.qpos.copy()

    def com(self, pelvis, joints_deg: dict):
        self.set_q(pelvis, joints_deg)
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        return self.d.subtree_com[self.root].copy()

    def limits(self, option: str) -> dict:
        """서보 구성(params stage3.options 또는 walk.yaml options) → 관절마다 스톨·무부하 속도·토크 상한."""
        if option not in self._limits:
            from sim.stage3.servo import option_kinds
            kinds = option_kinds(self.P, option, self.joints)
            sp = [servo_params(self.P, kinds[j], volts=self.volts) for j in self.joints]
            self._limits[option] = {"stall": np.array([s["stall"] for s in sp]), "w0": np.array([s["w0"] for s in sp]),
                                    "cap": np.array([current_limit_nm(self.P, j, kinds[j]) for j in self.joints]), "kinds": kinds}
        return self._limits[option]


def sole_points(M: Model, g: Gait) -> list:
    """발바닥 옆모습의 점들(발 좌표 x, z): 평평한 곳의 두 끝 + 굴림 호를 따라 발판 끝까지. 호 반지름이 0이면 굴림 점이 발판 끝이다
    (그 밖의 판은 기울 때 바닥을 뚫으므로 없는 것으로 본다). 평발 걸음은 지금 발판 그대로."""
    h = M.h
    if g.kind != "roll":
        return [(M.sole[0], -h), (M.sole[1], -h)]
    out = [(g.x_heel, -h), (g.x_toe, -h)]
    for xp, R, end, sg in ((g.x_heel, g.r_heel, M.sole[0], -1.0), (g.x_toe, g.r_toe, M.sole[1], 1.0)):
        if R > 0:
            for f in (0.25, 0.5, 0.75, 1.0):
                dx = f * min(abs(end - xp), 0.95 * R)
                out.append((xp + sg * dx, -h + R - math.sqrt(R * R - dx * dx)))
    return out


def plan(M: Model, g: Gait) -> dict:
    """기준 동작 한 활보(2T). 닿지 않으면 {"ok": False, "why": …}."""
    T, Td, n = g.T, g.d * g.T, g.n
    N = 2 * n
    dt = T / n
    t = np.arange(N) * dt
    h, hy = M.h, M.hy
    yc = hy if g.y_cop is None else g.y_cop
    rolling = g.kind == "roll"
    a0, a1 = (g.x_heel, g.x_toe) if rolling else (g.a0, g.a1)
    bhs, bto = (math.radians(g.beta_hs), math.radians(g.beta_to)) if rolling else (0.0, 0.0)
    z_nom, c_off, zc = M.stand_height(g.knee if g.kind == "crouch" else g.phi + 5.0)
    om = math.sqrt(GRAV / zc)

    # ---- 1. 발마다 제 압력 중심(발 i가 t = iT에 X_i = i·s에 닿는다. 짝수 = 왼발) — 발 자세 일정과 같은 시각표
    tho = Td + g.t_ho * (T - Td)                           # 뒤꿈치 들기 시작(그 발이 닿은 뒤)

    def pitch(tau):
        """디딘 발의 기운 각(rad, 발끝 내림 +): 닿을 때 −beta_hs → 양발 지지 끝에 0 → t_ho부터 beta_to까지."""
        if not rolling:
            return 0.0
        if tau < Td:
            return -bhs * (1.0 - float(_blend(tau / Td, "cos")))
        if tau < tho:
            return 0.0
        return bto * float(_blend((tau - tho) / (T + Td - tho), "cos"))

    def own_cop(tau):
        """디딘 발 제 압력 중심(발목 기준 x)."""
        if rolling:
            b_ = pitch(tau)
            if tau < Td:
                return g.x_heel + g.r_heel * b_
            if tau < tho:
                return g.x_heel + (tau - Td) / max(tho - Td, 1e-9) * (g.x_toe - g.x_heel)
            return g.x_toe + g.r_toe * b_
        return a0 + float(np.clip((tau - Td) / (T - Td), 0.0, 1.0)) * (a1 - a0)

    def cop(tt):
        i = math.floor(tt / T + 1e-12)
        tau = tt - i * T
        sg = 1.0 if i % 2 == 0 else -1.0
        lead = i * g.s + own_cop(tau)
        if tau < Td:
            lam = tau / Td
            trail = (i - 1) * g.s + own_cop(tau + T)
            return ((1 - lam) * trail + lam * lead, (2 * lam - 1.0) * sg * yc, lam, i, lead, trail)
        return (lead, sg * yc, 1.0, i, lead, lead)

    rows = [cop(x) for x in t]
    cp = np.array([r_[:2] for r_ in rows])
    lam = np.array([r_[2] for r_ in rows])
    idx = np.array([r_[3] for r_ in rows])
    own = np.array([r_[4:6] for r_ in rows])               # 앞발·뒷발 제 압력 중심(세계 x)
    xt, xdt = _periodic_filter(cp[:, 0] - g.v * t, 2 * T, om)
    y, yd = _periodic_filter(cp[:, 1], 2 * T, om)
    x, xd = xt + g.v * t, xdt + g.v

    # ---- 3. 발 자세: 발 i의 발목 (x, z, 피치)
    def stance_pose(i, tau):
        X = i * g.s
        b_ = pitch(tau)
        if b_ < 0:
            ax, az = rocker(X, b_, g.x_heel, g.r_heel, h)
        elif b_ > 0:
            ax, az = rocker(X, b_, g.x_toe, g.r_toe, h)
        else:
            ax, az = X, h
        return ax, az, b_

    pts = sole_points(M, g)

    def low_point(az, b):
        return min(az - xs * math.sin(b) + zs_ * math.cos(b) for xs, zs_ in pts)

    eps = 1e-4 * T
    lo_pose = np.array(stance_pose(0, T + Td - 1e-9))     # 발 0이 떠나는 자세(X = 0 기준)
    lo_vel = (lo_pose - np.array(stance_pose(0, T + Td - eps))) / eps * (T - Td)      # 떠나는 순간의 빠르기(휘두르는 시간 단위)
    td_pose = np.array(stance_pose(2, 0.0))               # 발 2가 닿는 자세

    v0x = (g.v if g.kind != "crouch" else 0.0) * (T - Td)   # 편 무릎: 떼는 순간 발이 몸과 같은 빠르기로 앞으로(다리가 늘어나지 않게). 웅크린 걸음은 0

    def swing_pose(a, Hc):
        """떠난 자세 → 닿을 자세. 높이·기운 각은 코사인(또는 사다리꼴) 보간에 떠나는 순간 구르던 빠르기를 이어 받아 처음 30% 동안 스러지게 더한다.
        앞뒤는 3차 보간: 처음 빠르기 v0x(위), 끝 빠르기 0."""
        b_ = float(_blend(a, g.swing))
        carry = lo_vel * (a * (1.0 - a / 0.3) ** 2 if a < 0.3 else 0.0)
        p_ = lo_pose + b_ * (td_pose - lo_pose) + carry
        if v0x:
            ax = (2 * a ** 3 - 3 * a ** 2 + 1) * lo_pose[0] + (a ** 3 - 2 * a ** 2 + a) * v0x + (-2 * a ** 3 + 3 * a ** 2) * td_pose[0]
        else:
            ax = float(p_[0])
        return float(ax), float(p_[1] + Hc * math.sin(math.pi * a) ** 2), float(p_[2])

    Hc = max(0.0, g.c - low_point(*swing_pose(0.5, 0.0)[1:]))
    aa = np.linspace(0.03, 0.97, 48)
    for _ in range(6):                                     # 휘두르는 내내 바닥에 닿지 않게
        worst = min((low_point(*swing_pose(a, Hc)[1:]), a) for a in aa)
        if worst[0] >= 0.0:
            break
        Hc += -worst[0] / max(math.sin(math.pi * worst[1]) ** 2, 0.05) + 1e-4

    def foot_at(side_i, tt):
        """side_i: 0 = 왼발(짝수 걸음), 1 = 오른발. → (발목 x, z, 피치, 디딤 여부)."""
        i = 2 * math.floor((tt / T - side_i) / 2 + 1e-12) + side_i          # 이 발이 가장 최근에 닿은 걸음 번호
        tau = tt - i * T
        if tau < T + Td:
            ax, az, b = stance_pose(i, tau)
            return ax, az, b, True
        a = (tau - (T + Td)) / (T - Td)
        ax, az, b = swing_pose(a, Hc)
        return ax + i * g.s, az, b, False

    feet = {s: np.array([foot_at(k, x) for x in t]) for k, s in enumerate(SIDES)}     # (N, 4)

    # ---- 4·5. 골반과 역운동학(무게중심 맞추기 2번)
    lmax = math.sqrt(M.L1 ** 2 + M.L2 ** 2 + 2 * M.L1 * M.L2 * math.cos(math.radians(g.phi)))
    off = np.tile(c_off, (N, 1))
    Q = np.zeros((N, len(M.joints)))
    pel = np.zeros((N, 3))
    for it in range(3):
        px, py = x - off[:, 0], y - off[:, 1]
        if g.kind == "crouch":
            pz = np.full(N, z_nom)
        else:
            az = {s_: feet[s_][:, 1] * 1000.0 for s_ in SIDES}
            dx = {s_: (feet[s_][:, 0] - px) * 1000.0 for s_ in SIDES}
            dy = -py * 1000.0                                   # 발목 y = ±hy, 고관절 y = 골반 y ± hy → 골반이 옆으로 간 만큼 다리가 기운다

            def z_of(s_, ks, phi):
                """다리 s_의 무릎이 phi(rad)일 때 골반 높이(mm). 닿지 않으면 nan."""
                l2 = M.L1 ** 2 + M.L2 ** 2 + 2 * M.L1 * M.L2 * np.cos(phi)
                r2 = l2 - dx[s_][ks] ** 2
                q2 = (M.rp + np.sqrt(np.maximum(r2, 0.0))) ** 2 - dy[ks] ** 2
                return np.where((r2 > 0) & (q2 > 0), az[s_][ks] - M.rp + np.sqrt(np.maximum(q2, 0.0)), np.nan)

            def phi_of(s_, k, z_mm):
                """골반 높이 z에서 다리 s_의 무릎(rad). 닿지 않으면 None."""
                m_ = math.hypot(dy[k], z_mm + M.rp - az[s_][k])
                cph = (dx[s_][k] ** 2 + (m_ - M.rp) ** 2 - M.L1 ** 2 - M.L2 ** 2) / (2 * M.L1 * M.L2)
                return None if cph > 1.0 else math.acos(max(cph, -1.0))

            ph0 = math.radians(g.phi)
            zmm = np.zeros(N)
            n_d = max(1, int(round(g.d * n)))
            n_load, n_pre = max(1, int(round(g.load * n))), max(1, int(round(g.pre * n)))
            dips = []
            for i in (0, 1):
                lead, old = SIDES[i], SIDES[1 - i]
                k0 = i * n
                kt = k0 + n_d                                              # 뒷발이 떠나는 표본
                z_end = float(z_of(old, np.array([k0]), ph0)[0])            # 닿는 순간: 뒷다리(무릎 phi)가 정한 높이
                z_max = float(z_of(lead, np.array([k0]), ph0)[0])           #            앞다리(무릎 phi)가 닿을 수 있는 높이
                if math.isnan(z_end) or math.isnan(z_max):
                    return {"ok": False, "why": "걸음이 다리 길이보다 길다"}
                if z_end > z_max:
                    dips.append((k0, z_end - z_max))
                # 양발 지지: 뒷다리(무릎 phi) 높이 − dip·u²(뒷무릎이 빠르기 0에서 풀린다), 앞다리가 닿는 높이는 넘지 않는다
                kd = np.arange(k0, kt + 1)
                zd = np.fmin(z_of(old, kd, ph0) - g.dip_mm * ((kd - k0) / n_d) ** 2, z_of(lead, kd, ph0))
                if np.isnan(zd).any():
                    return {"ok": False, "why": "양발 지지 동안 닿지 않는다"}
                zmm[kd[:-1]] = zd[:-1]
                z_to = float(zd[-1])
                # 한발 지지: 앞다리 무릎을 뒷발이 떠난 순간의 각 → phi로 펴고 그 뒤로 phi
                pto = phi_of(lead, kt % N, z_to)
                if pto is None:
                    return {"ok": False, "why": "뒷발이 떠날 때 앞다리가 닿지 않는다"}
                ks = np.arange(kt, k0 + n)
                sched = ph0 + (max(pto, ph0) - ph0) * (1.0 - _blend((ks - kt) / n_load, "cos"))
                zz = z_of(lead, ks, sched)
                if np.isnan(zz).any():
                    return {"ok": False, "why": "디딘 다리가 닿지 않는다"}
                zo = z_of(old, ks, ph0)                                     # 휘두르는 다리(무릎 phi)가 닿는 높이 — 뗀 직후와 닿기 직전에 걸린다
                if np.isnan(zo).any():
                    return {"ok": False, "why": "휘두르는 다리가 닿지 않는다"}
                zmm[ks] = np.minimum(zz, zo)
            for k0, dz in dips:
                for j in range(1, n_pre + 1):
                    zmm[(k0 - j) % N] -= dz * float(_blend(1.0 - j / n_pre, "cos"))
            pz = zmm / 1000.0
        for k in range(N):
            pelvis = np.array([px[k], py[k], pz[k]])
            out = dict(M.arms)
            for s in SIDES:
                ax, az, b, _st = feet[s][k]
                A = (np.array([ax, hy if s == "l" else -hy, az]) - pelvis) * 1000.0
                try:
                    q = ik.ik(M.G[s], A, ik.Ry(b))
                except ValueError:
                    return {"ok": False, "why": f"역운동학이 닿지 않는다({s}, {'디딤' if _st > 0.5 else '휘두름'}, 걸음의 {(k % n) / n:.2f})"}
                out.update({f"{s}_{j}": float(v) for j, v in zip(LEG, q)})
            if it < 2:
                c = M.com(pelvis, out)
                off[k] += c[:2] - np.array([x[k], y[k]])
            Q[k] = [out.get(j, 0.0) for j in M.joints]
            pel[k] = pelvis
    return {"ok": True, "t": t, "dt": dt, "Q": Q, "pelvis": pel, "com": np.column_stack([x, y]), "com_vel": np.column_stack([xd, yd]),
            "cop": cp, "lam": lam, "idx": idx, "own": own, "feet": feet, "om": om, "zc": zc, "Hc": Hc}


def dynamics(M: Model, g: Gait, tr: dict) -> dict:
    """관절 속도(rad/s)와 토크(N·m) — (N, 관절 수). 토크 = 역동역학 − 발 반력(한발: 그 발, 양발: 하중 비 가중)."""
    m, d = M.m, M.d
    Q, pel, dt = tr["Q"], tr["pelvis"], tr["dt"]
    N = len(Q)
    stride = 2 * g.s
    qpos = np.zeros((N + 2, m.nq))
    for k in range(-1, N + 1):
        kk = k % N
        p = pel[kk].copy()
        p[0] += stride * ((k - kk) // N)
        qpos[k + 1] = M.set_q(p, dict(zip(M.joints, Q[kk])))
    vf = np.zeros((N + 1, m.nv))
    for k in range(N + 1):
        mujoco.mj_differentiatePos(m, vf[k], dt, qpos[k], qpos[k + 1])
    vel = 0.5 * (vf[:-1] + vf[1:])
    acc = (vf[1:] - vf[:-1]) / dt
    tau = np.zeros((N, len(M.joints)))
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    hy = M.hy
    for k in range(N):
        d.qpos[:] = qpos[k + 1]
        d.qvel[:] = vel[k]
        d.qacc[:] = acc[k]
        mujoco.mj_inverse(m, d)
        qf = d.qfrc_inverse.copy()
        i, lam = int(tr["idx"][k]), float(tr["lam"][k])
        lead = "l" if i % 2 == 0 else "r"
        trail = "r" if lead == "l" else "l"
        sup = [(lead, np.array([tr["own"][k, 0], hy if lead == "l" else -hy, 0.0]), max(lam, 0.02))]
        if lam < 1.0:
            sup.append((trail, np.array([tr["own"][k, 1], hy if trail == "l" else -hy, 0.0]), max(1.0 - lam, 0.02)))
        A, wts = [], []
        for s, pt, wt in sup:
            mujoco.mj_jac(m, d, jp, jr, pt, M.foot[s])
            A.append(np.vstack([jp, jr]).T.copy())
            wts += [wt] * 6
        Ab = np.hstack([a_[:6] for a_ in A])
        Wi = np.diag(wts)
        wsol = Wi @ Ab.T @ np.linalg.solve(Ab @ Wi @ Ab.T + 1e-9 * np.eye(6), qf[:6])
        for n_, a_ in enumerate(A):
            qf -= a_ @ wsol[6 * n_:6 * n_ + 6]
        tau[k] = qf[M.vadr]
    tau = (np.roll(tau, 1, axis=0) + tau + np.roll(tau, -1, axis=0)) / 3.0      # 다리가 바뀌는 표본의 차분 꼭지를 3표본(약 15 ms) 평균으로
    return {"qd": vel[:, M.vadr], "tau": tau}


def evaluate(M: Model, g: Gait, options=("R3",)) -> dict:
    """기준 동작 하나의 판정: 서보 구성마다 관절·구간(디딤·휘두름) 쓰임 최대, 범위 넘음, 지표 몇 개."""
    tr = plan(M, g)
    if not tr["ok"]:
        return {"ok": False, "why": tr["why"], "gait": asdict(g)}
    Q = tr["Q"]
    over = [(j, float(Q[:, i].min()), float(Q[:, i].max())) for i, j in enumerate(M.joints)
            if Q[:, i].min() < M.lo[i] - 1e-6 or Q[:, i].max() > M.hi[i] + 1e-6]
    dyn = dynamics(M, g, tr)
    qd, tau = dyn["qd"], dyn["tau"]
    N = len(Q)
    st = {s: tr["feet"][s][:, 3] > 0.5 for s in SIDES}
    res = {"ok": True, "gait": asdict(g), "range_over": [(j, round(a, 1), round(b, 1)) for j, a, b in over], "use": {}, "limit": {}, "limit_core": {}}
    tau_k = (np.arange(N) % g.n) / g.n                      # 걸음 안의 시각(0~1)
    ss = (tr["lam"] >= 1.0) & (tau_k >= g.d + g.load) & (tau_k <= 1.0 - g.pre)   # 한발 지지 가운데: 다리가 바뀌는 구간(양발 지지, 닿은 뒤 load, 닿기 전 pre)을 뺀 것
    for opt in options:
        lim = M.limits(opt)
        use = {}
        worst, wj, worst_ss, wj_ss = 0.0, None, 0.0, None
        for jn in LEG:
            row = {}
            for ph in ("stance", "swing"):
                u = w = tq = us = 0.0
                for s in SIDES:
                    i = M.joints.index(f"{s}_{jn}")
                    mk = st[s] if ph == "stance" else ~st[s]
                    if not mk.any():
                        continue
                    uu = np.abs(qd[:, i]) / lim["w0"][i] + np.abs(tau[:, i]) / lim["stall"][i]
                    if np.isfinite(lim["cap"][i]):
                        uu = np.maximum(uu, np.abs(tau[:, i]) / lim["cap"][i])
                    u, w, tq = max(u, float(uu[mk].max())), max(w, float(np.abs(qd[mk, i]).max() / lim["w0"][i])), max(tq, float(np.abs(tau[mk, i]).max()))
                    if (mk & ss).any():
                        us = max(us, float(uu[mk & ss].max()))
                row[ph] = {"use": round(u, 3), "use_core": round(us, 3), "speed": round(w, 3), "torque": round(tq, 3)}
                if u > worst:
                    worst, wj = u, f"{jn}:{ph}"
                if us > worst_ss:
                    worst_ss, wj_ss = us, f"{jn}:{ph}"
            use[jn] = row
        res["use"][opt] = use
        res["limit"][opt] = {"use": round(worst, 3), "joint": wj, "feasible": bool(worst <= 1.0 and not over)}
        res["limit_core"][opt] = {"use": round(worst_ss, 3), "joint": wj_ss, "feasible": bool(worst_ss <= 1.0 and not over)}
    # 지표
    k_l = [k for k in range(N) if st["l"][k] and not st["r"][k]]
    kn = np.radians(Q[:, M.joints.index("l_knee")])
    front = np.full(N, -np.inf)
    x_front = max(p_[0] for p_ in sole_points(M, g))
    for s in SIDES:
        f = tr["feet"][s]
        tip = f[:, 0] + x_front * np.cos(f[:, 2])
        front = np.where(st[s], np.maximum(front, tip), front)
    xi = tr["com"][:, 0] + tr["com_vel"][:, 0] / tr["om"]
    res["m"] = {"midstance_knee_deg": round(float(np.degrees(kn[k_l[len(k_l) // 2]])), 2) if k_l else None,
                "knee_max_deg": round(float(Q[:, M.joints.index("l_knee")].max()), 1),
                "sway": round(float((tr["com"][:, 1].max() - tr["com"][:, 1].min()) / 2), 5),
                "bob": round(float(tr["pelvis"][:, 2].max() - tr["pelvis"][:, 2].min()), 5),
                "fall_ratio": round(float(np.mean(xi > front)), 3), "step_time": round(g.T, 4), "lift": round(float(tr["Hc"]), 5),
                "cop_back": round(float(max(0.0, -np.diff(np.concatenate([tr["cop"][:, 0], [tr["cop"][0, 0] + 2 * g.s]])).min())), 5),
                "pelvis_z": round(float(tr["pelvis"][:, 2].mean()), 5)}
    return res


# ---------------------------------------------------------------- 찾기
def human_step(v: float, C=None) -> float:
    """같은 프루드 수에서 사람의 걸음 길이(m): 활보 ÷ L = a·Fr^b (Alexander 1976)의 절반."""
    C = C or walk.cfg()
    L, h = C["robot"]["leg_m"], C["human"]["alexander"]
    return 0.5 * h["a"] * (v * v / (GRAV * L)) ** h["b"] * L


def candidates(C=None) -> list:
    """(이름, Gait 인자 사전) 목록 — params/walk.yaml budget.grid."""
    import itertools
    C = C or walk.cfg()
    B = C["budget"]
    out = []
    for fam, spec in B["families"].items():
        base = dict(spec.get("base") or {})
        keys = list(spec["grid"])
        for combo in itertools.product(*[spec["grid"][k] for k in keys]):
            kw = dict(base)
            for k, val in zip(keys, combo):
                if isinstance(val, dict):
                    kw.update(val)
                else:
                    kw[k] = val
            out.append((fam, kw))
    return out


def _search_one(args):
    fam, kw, vs, ks, ds, cs, options = args
    M = _search_one.M if hasattr(_search_one, "M") else Model()
    _search_one.M = M
    rows = []
    for v in vs:
        sh = human_step(v)
        for k, d, c in ((k, d, c) for k in ks for d in ds for c in cs):
            g = Gait(v=float(v), s=float(k * sh), d=float(d), c=float(c), **kw)
            r = evaluate(M, g, options)
            row = {"fam": fam, "kw": kw, "v": float(v), "k": float(k), "d": float(d), "c": float(c), "ok": r["ok"]}
            if r["ok"]:
                row.update({"over": bool(r["range_over"]), "m": r["m"],
                            "full": {o: [r["limit"][o]["use"], r["limit"][o]["joint"]] for o in options},
                            "core": {o: [r["limit_core"][o]["use"], r["limit_core"][o]["joint"]] for o in options}})
            rows.append(row)
    return rows


def search(jobs=None, log=print):
    """걸음 방식 × 서보 구성의 속도 천장 격자 → out/reports/walk_w0_budget.json."""
    import json
    import multiprocessing as mp
    import time
    C = walk.cfg()
    B = C["budget"]
    vs = [round(x, 3) for x in np.arange(B["v"][0], B["v"][1] + 1e-9, B["v"][2])]
    tasks = [(fam, kw, vs, B["step_k"], B["d"], B["c"], tuple(B["options"])) for fam, kw in candidates(C)]
    log(f"속도 예산 격자: 걸음 방식 조합 {len(tasks)}개 × 속도 {len(vs)} × 걸음 길이 {len(B['step_k'])} × 양발 {len(B['d'])} × 발 여유 {len(B['c'])}")
    t0 = time.time()
    rows = []
    with mp.get_context("spawn").Pool(int(jobs or B["jobs"])) as pool:
        for i, r in enumerate(pool.imap_unordered(_search_one, tasks)):
            rows += r
            if (i + 1) % 10 == 0:
                log(f"  {i + 1}/{len(tasks)}  {time.time() - t0:.0f}s")
    out = ROOT / "out" / "reports" / "walk_w0_budget.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"walk_version": C["version"], "rows": rows}, ensure_ascii=False))
    log(f"→ {out} ({len(rows)}줄, {time.time() - t0:.0f}s)")
    return rows


def ceilings(rows, C=None, mode="core", human=True, c_max=None, knee_max=None) -> dict:
    """걸음 방식 × 서보 구성마다 가장 빠른 '되는' 속도와 그 조합. mode: core(한발 지지 가운데만) | full(다리 바뀜 포함).
    human: 걸음 길이를 사람 기준의 0.8~1.25배로 묶는다. c_max: 발 여유 상한(같은 여유끼리 견줄 때는 c_only). knee_max: 지지 중간 무릎 상한(deg)."""
    C = C or walk.cfg()
    lo, hi = C["budget"]["human_k"]
    out = {}
    for r in rows:
        if not r["ok"] or r["over"]:
            continue
        if human and not (lo - 1e-9 <= r["k"] <= hi + 1e-9):
            continue
        if c_max is not None and abs(r["c"] - c_max) > 1e-9:
            continue
        if knee_max is not None and (r["m"]["midstance_knee_deg"] is None or r["m"]["midstance_knee_deg"] > knee_max):
            continue
        for o, (u, j) in r[mode].items():
            if u > 1.0:
                continue
            key = (r["fam"], o)
            if key not in out or r["v"] > out[key]["v"] or (r["v"] == out[key]["v"] and u < out[key]["use"]):
                out[key] = {"v": r["v"], "use": u, "joint": j, "k": r["k"], "d": r["d"], "c": r["c"], "kw": r["kw"], "m": r["m"]}
    return out


def main():
    import argparse
    import json
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("search", "table"))
    ap.add_argument("--jobs", type=int)
    a = ap.parse_args()
    if a.cmd == "search":
        search(a.jobs)
    rows = json.loads((ROOT / "out" / "reports" / "walk_w0_budget.json").read_text())["rows"]
    C = walk.cfg()
    for mode in ("core", "full"):
        for c in C["budget"]["c"]:
            ce = ceilings(rows, C, mode, True, c)
            print(f"[{mode}] 발 여유 {c * 1000:.0f} mm, 걸음 길이 사람 기준 0.8~1.25배")
            for fam in C["budget"]["families"]:
                print("   %-8s " % fam + "  ".join("%s %.2f(%s)" % (o, ce[(fam, o)]["v"], ce[(fam, o)]["joint"]) if (fam, o) in ce else f"{o} —" for o in C["budget"]["options"]))


if __name__ == "__main__":
    main()
