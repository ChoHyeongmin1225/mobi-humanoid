"""단계 3.6 머리 시뮬(SPEC v1.9 5장·11장 3.6, v1.11) — 가장 큰 대상 폰(175 × 85 × 16, 280 g), 1호기 R3 이름값, 10.2 V.

    python -m sim.stage3.head36 all        # 약 3분 → out/reports/stage36_head.json
    python -m sim.stage3.head36 fall       # 넘어짐 머리 반사만(약 1분)

- 목 토크: 정적(몸통을 롤·피치 ±10°로 기울인 채 팬·틸트 격자, 중력 토크 = qfrc_bias)과 동적(고개 동작 params stage3.head36.motions,
  걸으며 따라 보기, 1호기 걸음새). 판정은 10장 게이트 — 순간 < 10.2 V 스톨 × 0.8, 계속하는 동작은 10초 RMS ≤ 연속 한도,
  짧은 동작(계단 고개 동작)은 그 동작 + 서기로 채운 1분 창 RMS.
- 폰 앞 방향 관성력(5장 시험 기준): 물리 단계마다 받침이 폰에 줘야 하는 힘 F = m(a − g)와 모멘트에서
  (가) 가운데 당김 = −F·n(n = 화면 바깥 법선, 자석이 당겨야 하는 힘, 중력 포함), (나) 아래 앞 모서리(받침 패드) 축 젖힘 —
  필요한 모멘트 ÷ (폭/2) = 시험처럼 가운데를 당긴 것과 같은 힘(회전 관성 포함), (다) 순수 관성(중력 뺌) −m·a·n.
  기준: max((가), (나)) × 3 < head.pull_off_min_n(10 N). 받침판 가장자리 축으로 옆으로 젖히는 하중(자석 링 가운데 힘)은 참고.
- 넘어짐 머리 반사(5장·6장): 서 있는 로봇의 고개를 무작위 자세로 두고 몸통을 앞·뒤·왼쪽·오른쪽으로 밀어(방향 ±20°, 충격량 무작위)
  몸통 기울기 50°에서 몸 관절 Goal PWM 100(885 중)·목표 고정, 목은 반사 자세. v0.11부터 기본은 params safety.fall(앞 → 지금 돌린 쪽
  ±90° + 들기 −50°, 뒤 → 숙임 +20°, 옆 → 위로 가는 옆 ±90°, 정면 근처 규칙·반사 속도). SPEC v1.9 규칙은 변형 spec50(비교).
  바닥 접촉 모델: 단계 3 MJCF에서 모든 부품 상자가 바닥과만 닿게(자기 충돌은 감시 몫이라 끔). 폰이 바닥에 처음 닿는 면(화면·뒤·모서리),
  처음 바닥에 닿는 몸체, 누운 뒤 화면 방향. 반사를 끈 같은 경우와 나란히.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load
from sim.stage3 import gate31 as g31
from sim.stage3 import gate32 as g32
from sim.stage3 import gate33 as g33
from sim.stage3 import scenarios as sc
from sim.stage3 import servo as sv
from sim.stage3.gate import _clean, judge

OUT = ROOT / "out" / "reports" / "stage36_head.json"
SIM_DIR = ROOT / "out" / "sim"
OPTION = "R3"
G_UP = np.array([0.0, 0.0, 9.81])
PHONE_GEOM = "phone__0"


# ================================================================ 폰 하중
class PhoneProbe:
    """물리 단계마다 폰에 걸리는 하중(N). 폰 상자 geom(헤드 몸체)의 가속도(mj_objectAcceleration, 중력 오프셋 포함 = a − g)."""

    def __init__(self, sim, P, mass_g=None, keep_series=False):
        m = sim.m
        self.gid = m.geom(PHONE_GEOM).id
        self.mk = float(P.phone.mass_max if mass_g is None else mass_g) / 1000.0
        hx, hy, hz = (float(v) for v in m.geom_size[self.gid])
        self.h = (hx, hy, hz)
        self.I = self.mk / 3.0 * np.array([hy * hy + hz * hz, hx * hx + hz * hz, hx * hx + hy * hy])   # 균일 상자, 폰 축
        self.rp = P.head_parts.plate_d / 2 / 1000.0
        self.acc, self.vel = np.zeros(6), np.zeros(6)
        self.max = {k: [0.0, 0.0] for k in ("pull", "tip", "inertial", "yaw")}     # [N, 시각 s]
        self.series = [] if keep_series else None
        self.last = (0.0, 0.0)

    def __call__(self, sim):
        m, d = sim.m, sim.d
        mujoco.mj_rnePostConstraint(m, d)
        mujoco.mj_objectAcceleration(m, d, mujoco.mjtObj.mjOBJ_GEOM, self.gid, self.acc, 0)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, self.gid, self.vel, 0)
        R = d.geom_xmat[self.gid].reshape(3, 3)
        n, ey, ez = R[:, 0], R[:, 1], R[:, 2]
        a = self.acc[3:]
        F = self.mk * a                                     # 받침이 폰에 줘야 하는 힘(세계)
        pull = -float(F @ n)
        inert = -self.mk * float((a - G_UP) @ n)
        al, w = self.acc[:3], self.vel[:3]
        Iw = R @ np.diag(self.I) @ R.T
        Mc = Iw @ al + np.cross(w, Iw @ w)
        hx, hy, hz = self.h
        rO = R @ np.array([-hx, 0.0, hz])                   # 아래 앞 모서리(받침 패드 위 앞 끝) → 폰 가운데
        tip = -float((Mc + np.cross(rO, F)) @ ey) / hz
        yaw = 0.0
        for sgn in (1.0, -1.0):                             # 받침판 ±y 가장자리(폰 뒷면) 세로 축 → 반대쪽 끝이 앞으로 들림
            rP = R @ np.array([hx, -sgn * self.rp, 0.0])
            Mz = float((Mc + np.cross(rP, F)) @ ez)
            yaw = max(yaw, (-Mz if sgn > 0 else Mz) / self.rp)
        t = float(d.time)
        self.last = (pull, tip)
        for k, v in (("pull", pull), ("tip", tip), ("inertial", inert), ("yaw", yaw)):
            if v > self.max[k][0]:
                self.max[k] = [v, t]
        if self.series is not None:
            self.series.append((t, pull, tip))

    def summary(self):
        out = {k: {"n": round(v[0], 3), "t": round(v[1], 3)} for k, v in self.max.items()}
        out["worst_n"] = round(max(self.max["pull"][0], self.max["tip"][0]), 3)
        return out


class ProbedSim(sv.Sim):
    """폰 하중 프로브를 붙인 Sim(g31.walk31·scenarios 안에서 sc.Sim을 바꿔 끼운다 — 일꾼 프로세스에서만)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.probe = PhoneProbe(self, self.P)
        self.on_step = self.probe


def _with_probe(fn, *a, **k):
    orig = sc.Sim
    sc.Sim = ProbedSim
    try:
        return fn(*a, **k)
    finally:
        sc.Sim = orig


# ================================================================ 고개 동작
def head_target(mo, t: float) -> dict:
    if "steps" in mo:
        pan = tilt = 0.0
        for ts, p, q in mo.steps:
            if t >= ts:
                pan, tilt = float(p), float(q)
        return {"neck_pan": pan, "neck_tilt": tilt}
    s = mo.sine
    e = 0.5 - 0.5 * math.cos(math.pi * min(1.0, t / float(mo.get("ramp_s", 1.0))))   # 처음 ramp_s 동안 0에서 키운다
    return {"neck_pan": e * s.pan[0] * math.sin(2 * math.pi * s.pan[1] * t),
            "neck_tilt": e * (s.tilt[0] + s.tilt[1] * math.sin(2 * math.pi * s.tilt[2] * t))}


class Profile:
    """계단 목표 → 사다리꼴 속도 목표(정책 주기). 남은 거리가 멈추는 거리(v²/2a) 안이면 줄이고, 아니면 v_max까지 늘린다."""

    def __init__(self, v_max_dps, a_max_dps2, dt, start=None):
        self.v, self.a, self.dt = float(v_max_dps), float(a_max_dps2), float(dt)
        self.pos = dict(start or {})
        self.vel = {k: 0.0 for k in self.pos}

    def __call__(self, goal: dict) -> dict:
        out = {}
        for j, g in goal.items():
            x, u = self.pos.get(j, g), self.vel.get(j, 0.0)
            e = g - x
            if abs(e) < 1e-9 and abs(u) < 1e-9:
                out[j] = g
                continue
            s = math.copysign(1.0, e) if abs(e) > 1e-12 else -math.copysign(1.0, u)
            stop = u * u / (2 * self.a)
            if u * s > 0 and abs(e) <= stop + abs(u) * self.dt:      # 멈출 때
                u_new = u - s * self.a * self.dt
                if u_new * s < 0:
                    u_new = 0.0
            else:
                u_new = max(-self.v, min(self.v, u + s * self.a * self.dt))
            x_new = x + 0.5 * (u + u_new) * self.dt
            if (g - x_new) * s < 0 or (abs(g - x_new) < self.a * self.dt * self.dt and abs(u_new) < self.a * self.dt):
                x_new, u_new = g, 0.0                                 # 지나치거나 거의 닿으면 목표에 붙인다
            self.pos[j], self.vel[j] = x_new, u_new
            out[j] = x_new
        return out


def head_scene(P, option, motion, sim_cls=None, sim_kw=None, profiled=True):
    """서기 자세(IMU 발목 보정)에서 고개 동작. profiled면 계단 목표를 params neck.gaze 한계(v0.11 — 단계 4 GAZE 기본값)로 따라간다. 반환 (sim, ok)."""
    opt = g31.resolve(P, option)
    mo = P.stage3.head36.motions[motion]
    cls = sim_cls or ProbedSim
    kw = {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"], **(sim_kw or {})}
    sim = cls(opt["variant"], P, None, **kw)
    sim.set_pose(sc.stand_pose(P))
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    st = sc.stand_pose(P)
    hz = P.stage3.policy_hz
    pr = P.neck.gaze
    prof = Profile(pr.v_max_dps, pr.a_max_dps2, 1.0 / hz, {"neck_pan": 0.0, "neck_tilt": 0.0}) if profiled and "steps" in mo else None
    ok = True
    for k in range(int(round(float(mo.seconds) * hz))):
        tg = dict(st)
        h = head_target(mo, k / hz)
        tg.update(prof(h) if prof else h)
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(True)
        if sim.fallen():
            ok = False
            break
    return sim, ok


def _head_job(args):
    motion, profiled = args
    P = load()
    V = float(P.actuation.judge_voltage)
    sim, ok = head_scene(P, OPTION, motion, profiled=profiled)
    st, (t, tau, _q) = judge(P, sim)
    dt = float(np.median(np.diff(t))) if len(t) > 1 else sim.dt
    dur = len(t) * dt
    for i, j in enumerate(sim.joints):
        ss = float(np.sum(tau[:, i].astype(float) ** 2) * dt)
        st[j]["sumsq"] = ss
        st[j]["rms_all"] = math.sqrt(ss / dur) if dur > 0 else 0.0
    res = {"ok": ok, "joints": st, "duration_s": dur}
    mo = P.stage3.head36.motions[motion]
    if str(mo.kind) == "short":                          # 그 동작 한 번 + 나머지를 같은 조건 서기로 채운 1분 창
        stand = g32._static32((OPTION, "stand", V, None, None))[-1]
        g32.short_judge(res, stand if stand["ok"] else None, float(P.stage3.motions32.short_window_s))
    keys = ("peak", "peak_lim", "rms", "rms_lim", "rms60", "pass")
    neck = {j: {k: st[j][k] for k in keys if k in st[j]} for j in ("neck_pan", "neck_tilt")}
    return motion + ("" if profiled else "_step"), {"ok": ok, "neck": neck, "worst_joint": _worst(st), "phone": sim.probe.summary(),
                                                    "kind": str(mo.kind), "profiled": bool(profiled and "steps" in mo)}


def sv_variant(P):
    return g31.resolve(P, OPTION)["variant"]


def _worst(st):
    j = max(st, key=lambda k: st[k]["peak"] / st[k]["peak_lim"])
    return {"joint": j, "peak_ratio": round(st[j]["peak"] / st[j]["peak_lim"], 3)}


class TrackSim(ProbedSim):
    """걸으며 따라 보기: 목 목표를 보행 계획 밖에서(명령 때) 넣는다 — 걸음 생성기는 고개를 모르고(펌웨어처럼 GAZE는 목 서보로 바로),
    고개를 돌려 옮겨진 무게중심은 IMU·앞뒤 추정이 받는다. 계획 안(역운동학)에 넣으면 무게중심 맞춤이 다리 역운동학을 범위 밖으로
    밀어 21개 표본이 직전 해를 쓰고 앞먹임이 튀었다(발목 롤 212°)."""
    neck_fn = None

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.neck_t0 = None

    def command(self, angles_deg):
        if self.neck_fn is not None and self.neck_t0 is not None:
            angles_deg = dict(angles_deg, **type(self).neck_fn(self.d.time - self.neck_t0))
        return super().command(angles_deg)


def walk_track_fn(P):
    wt = P.stage3.head36.walk_track

    def fn(t):                                           # 처음 ramp_s 동안 0에서 키운다(시작 계단 없이)
        e = 0.5 - 0.5 * math.cos(math.pi * min(1.0, t / float(wt.ramp_s)))
        return {"neck_pan": e * wt.pan[0] * math.sin(2 * math.pi * wt.pan[1] * t),
                "neck_tilt": e * (wt.tilt[0] + wt.tilt[1] * math.sin(2 * math.pi * wt.tilt[2] * t))}
    return fn


def walk_scene(P, option, scen, neck_fn=None, sim_cls=None, gp=None, rand=None, arm_fn=None):
    """1호기 걸음새 한 번(g31.walk31). neck_fn이 있으면 걷는 동안 목 목표를 명령 때 넣는다. 반환 (결과, (sim, walker, 궤적))."""
    g33._use_best33()
    gp = gp or g32.gaits_for(P, option)[0][scen]["gp"]
    cls = sim_cls or (TrackSim if neck_fn else ProbedSim)
    if neck_fn:
        cls = type("TrackSimFn", (cls,), {"neck_fn": staticmethod(neck_fn)})
    orig_sim, orig_run = sc.Sim, sc.Walker.run_traj

    def run_traj(self, *a, **k):
        self.sim.neck_t0 = self.sim.d.time
        return orig_run(self, *a, **k)
    sc.Sim, sc.Walker.run_traj = cls, run_traj
    try:
        return g31.walk31(P, option, g32.base_scen(scen), gp, rand=rand, volts=float(P.actuation.judge_voltage), monitor_every=0,
                          dist_every=0, arm_fn=arm_fn, keep_trace=True)
    finally:
        sc.Sim, sc.Walker.run_traj = orig_sim, orig_run


def _walk_job(args):
    scen, track = args
    P = load()
    r, tr = walk_scene(P, OPTION, scen, neck_fn=walk_track_fn(P) if track else None)
    sim = tr[0] if tr else None
    out = {"ok": bool(r.get("ok")), "neck": {j: r["joints"][j] for j in ("neck_pan", "neck_tilt")} if r.get("joints") else None,
           "phone": sim.probe.summary() if sim is not None else None, "worst_joint": _worst(r["joints"]) if r.get("joints") else None}
    return f"{scen}{'_track' if track else ''}", out


# ================================================================ 정적 목 토크
def neck_static(P):
    """몸통을 롤·피치로 기울인 채(서기 자세) 팬·틸트 격자에서 목 관절 중력 토크(N·m)."""
    m = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{sv_variant(P)}.xml"))
    d = mujoco.MjData(m)
    st = sc.stand_pose(P)
    g = P.stage3.head36.static
    rng = lambda a: np.arange(a[0], a[1] + 1e-9, a[2])
    dof = {j: m.jnt_dofadr[m.joint(j).id] for j in ("neck_pan", "neck_tilt")}
    best = {j: (0.0, None) for j in dof}
    for r_ in rng(g.torso):
        for p_ in rng(g.torso):
            q = np.zeros(4)
            mujoco.mju_euler2Quat(q, np.radians([r_, p_, 0.0]), "xyz")
            for pan in rng(g.pan):
                for tilt in rng(g.tilt):
                    d.qpos[:] = m.qpos0
                    d.qpos[3:7] = q
                    for j, v in st.items():
                        d.qpos[m.jnt_qposadr[m.joint(j).id]] = math.radians(v)
                    d.qpos[m.jnt_qposadr[m.joint("neck_pan").id]] = math.radians(pan)
                    d.qpos[m.jnt_qposadr[m.joint("neck_tilt").id]] = math.radians(tilt)
                    d.qvel[:] = 0
                    mujoco.mj_forward(m, d)
                    for j, a in dof.items():
                        v = abs(float(d.qfrc_bias[a]))
                        if v > best[j][0]:
                            best[j] = (v, {"torso_roll": float(r_), "torso_pitch": float(p_), "pan": float(pan), "tilt": float(tilt)})
    sp = sv.servo_params(P, "XL430", volts=float(P.actuation.judge_voltage))
    return {j: {"nm": round(v, 4), "at": at, "cont_lim": round(sv.cont_limit(P, "XL430"), 3), "peak_lim": round(sp["peak_lim"], 3)}
            for j, (v, at) in best.items()}


# ================================================================ 넘어짐 머리 반사
def fall_xml(P, variant=None) -> str:
    """바닥 접촉 모델: 모든 부품 상자가 바닥과만 닿는다(conaffinity 1, contype 0 — 부품끼리는 안 닿음)."""
    variant = variant or sv_variant(P)
    SIM_DIR.mkdir(parents=True, exist_ok=True)
    path = SIM_DIR / f"stage36_fall_{variant}.xml"
    src = (ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{variant}.xml").read_text(encoding="utf-8")
    txt = src.replace('contype="0" conaffinity="0" group="1"', 'contype="0" conaffinity="1" group="1"')
    if not path.exists() or path.read_text(encoding="utf-8") != txt:   # 같으면 다시 쓰지 않는다(일꾼들이 같이 읽음)
        tmp = path.with_suffix(f".{__import__('os').getpid()}.tmp")
        tmp.write_text(txt, encoding="utf-8")
        tmp.replace(path)                                               # 바꿔치기(읽는 쪽이 빈 파일을 보지 않게)
    return str(path)


def fall_cases(P, n=None, seed=None):
    """방향마다 n번(기본 params stage3.head36.fall.n·seed): 미는 방향 ±spread, 충격량, 고개 팬·틸트 무작위(관절 범위 안 고르게)."""
    f = P.stage3.head36.fall
    rng = np.random.default_rng(int(f.seed if seed is None else seed))
    lo, hi = P.joint_ranges.neck_pan, P.joint_ranges.neck_tilt
    out = []
    for name, ang in f.dirs.items():
        imp = f.impulse_side_ns if name in ("left", "right") else f.impulse_ns
        for i in range(int(f.n if n is None else n)):
            out.append({"dir": name, "i": i, "angle_deg": float(ang) + float(rng.uniform(-f.spread_deg, f.spread_deg)),
                        "impulse_ns": float(rng.uniform(*imp)),
                        "pan": float(rng.uniform(lo[0], lo[1])), "tilt": float(rng.uniform(hi[0], hi[1]))})
    return out


class FloorWatch:
    """물리 단계마다: 폰–바닥 첫 접촉(면·시각), 몸체별 첫 바닥 접촉 시각."""

    def __init__(self, sim, P):
        m = sim.m
        self.floor = m.geom("floor").id
        self.phone = m.geom(PHONE_GEOM).id
        self.h = np.array(m.geom_size[self.phone], float)
        self.cos = float(P.stage3.head36.fall.screen_cos)
        from sim.stage3.model import sole_ids
        self.soles = {g for s in ("l", "r") for g in sole_ids(m, s)}
        self.first_body = {}
        self.phone_hits = []                       # [(시각, 면)]
        self.phone_probe = PhoneProbe(sim, P)
        self.t0 = None
        self.neck_adr = [m.jnt_qposadr[m.joint(j).id] for j in ("neck_pan", "neck_tilt")]
        self.at_first = None                       # 발 밖의 몸이 처음 바닥에 닿는 순간 {t, body, pan, tilt}
        self.at_phone = None                       # 폰이 처음 바닥에 닿는 순간
        self.pre_impact = 0.0                      # 판정 뒤 처음 닿기 전까지 폰 하중 최대(가운데 당김·젖힘 중 큰 것, N)
        # v0.12(3.7, SPEC v1.12 10장): 폰 몸체가 바닥에 닿는 동안 화면 아래 성분 최대, SPEC 정의 '화면이 닿음'(닿을 때 아래 성분 > screen_cos),
        # 폰이 처음 닿은 뒤 after_window_s 동안 목 두 서보 순간 비(|토크| ÷ 순간 한도)·받침–폰 반력(N) 최대 — 단계 4-1 '반사 뒤 목 힘 빼기'용
        self.contact_sd_max = None
        self.spec_hits = []                        # [(시각, 화면 아래 성분)] — 폰이 닿은 단계마다(바뀔 때만)
        self.win_s = float(P.stage3.head36.fall.get("after_window_s", 0.3))
        self.neck_i = [sim.joints.index(j) for j in ("neck_pan", "neck_tilt")]
        self.neck_lim = [float(sim.sp[i]["peak_lim"]) for i in self.neck_i]
        self.win = {"neck_pan_ratio": 0.0, "neck_tilt_ratio": 0.0, "holder_n": 0.0, "holder_pull_n": 0.0, "holder_push_n": 0.0,
                    "holder_shear_n": 0.0, "floor_n": 0.0}
        self.f6 = np.zeros(6)

    def _neck(self, d):
        return {"pan": round(math.degrees(d.qpos[self.neck_adr[0]]), 1), "tilt": round(math.degrees(d.qpos[self.neck_adr[1]]), 1)}

    def _screen_down(self, d):
        """화면 법선의 아래 방향 성분(1 = 화면이 바닥을 봄, −1 = 하늘)."""
        return round(float(-d.geom_xmat[self.phone].reshape(3, 3)[2, 0]), 3)

    def __call__(self, sim):
        m, d = sim.m, sim.d
        self.phone_probe(sim)
        if self.t0 is None:
            return
        before = self.at_first is None
        f_floor = np.zeros(3)
        touch = False
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor not in (c.geom1, c.geom2):
                continue
            g = c.geom2 if c.geom1 == self.floor else c.geom1
            if g in self.soles or m.body(m.geom_bodyid[g]).name.endswith("_foot"):
                continue
            b = m.body(m.geom_bodyid[g]).name
            self.first_body.setdefault(b, round(float(d.time) - self.t0, 3))
            if self.at_first is None:
                self.at_first = {"t": round(float(d.time) - self.t0, 3), "body": b, **self._neck(d), "screen_down": self._screen_down(d)}
            if g == self.phone and self.at_phone is None:
                self.at_phone = {"t": round(float(d.time) - self.t0, 3), **self._neck(d), "screen_down": self._screen_down(d)}
                self.t_phone = float(d.time)
            if g == self.phone:
                touch = True
                mujoco.mj_contactForce(m, d, i, self.f6)
                fw = c.frame.reshape(3, 3).T @ self.f6[:3]          # 접촉 좌표 → 세계(geom1이 geom2에 주는 힘)
                f_floor += fw if c.geom2 == self.phone else -fw
                R = d.geom_xmat[g].reshape(3, 3)
                p = R.T @ (c.pos - d.geom_xpos[g])
                nrm = c.frame[:3]
                cosn = abs(float(nrm @ R[:, 0]))
                tol = 1e-3
                if abs(p[0] - self.h[0]) < tol and cosn > self.cos:
                    face = "screen"
                elif abs(p[0] + self.h[0]) < tol and cosn > self.cos:
                    face = "back"
                else:
                    face = "edge"
                if not self.phone_hits or self.phone_hits[-1][1] != face:
                    self.phone_hits.append((round(float(d.time) - self.t0, 3), face))
        if before and self.at_first is None:                     # 이 물리 단계에도 발 밖 접촉이 없을 때만(첫 충돌 단계는 뺀다)
            self.pre_impact = max(self.pre_impact, *self.phone_probe.last)
        if touch:
            sd = self._screen_down(d)
            self.contact_sd_max = sd if self.contact_sd_max is None else max(self.contact_sd_max, sd)
            hit = sd > self.cos
            if not self.spec_hits or self.spec_hits[-1][1] != hit:
                self.spec_hits.append((round(float(d.time) - self.t0, 3), bool(hit), sd))
        if self.at_phone is not None and float(d.time) - self.t_phone <= self.win_s + 1e-9:
            w = self.win
            for k, (i, lim) in enumerate(zip(self.neck_i, self.neck_lim)):
                key = ("neck_pan_ratio", "neck_tilt_ratio")[k]
                w[key] = max(w[key], abs(float(d.ctrl[i])) / lim)
            R = d.geom_xmat[self.phone].reshape(3, 3)
            n = R[:, 0]
            F = self.phone_probe.mk * self.phone_probe.acc[3:] - f_floor   # 받침이 폰에 주는 힘 = m(a − g) − 바닥 힘
            fn = float(F @ n)
            w["holder_n"] = max(w["holder_n"], float(np.linalg.norm(F)))
            w["holder_pull_n"] = max(w["holder_pull_n"], -fn)            # 받침이 폰을 당겨야 하는 쪽(자석)
            w["holder_push_n"] = max(w["holder_push_n"], fn)             # 폰이 받침(패드)을 누르는 쪽
            w["holder_shear_n"] = max(w["holder_shear_n"], float(np.linalg.norm(F - fn * n)))
            w["floor_n"] = max(w["floor_n"], float(np.linalg.norm(f_floor)))


def _tilt_dir(sim, with_up=False):
    """몸통 기울기(deg)와 방향(front·back·side) — 몸통 좌표에서 본 세계 위 방향(with_up이면 그 벡터도)."""
    d, m = sim.d, sim.m
    R = d.xmat[m.body("base_link").id].reshape(3, 3)
    up_b = R.T @ np.array([0.0, 0.0, 1.0])
    ang = math.degrees(math.acos(max(-1.0, min(1.0, up_b[2]))))
    if abs(up_b[0]) >= abs(up_b[1]):
        out = ang, ("front" if up_b[0] < 0 else "back")
    else:
        out = ang, "side"
    return (*out, up_b) if with_up else out


def reflex_targets(spec: dict, pan_now: float, up_b=None, center_deg=None, center_rule=None, pan_lim=90.0) -> dict:
    """반사 목표. 팬 값:
    'current_side' = 지금 팬 쪽으로 끝까지(±pan_lim) — 앞으로 넘어질 때 화면을 옆으로. |팬| < center_deg면 center_rule로 고른다
    ('pan_sign' = 잰 팬 부호 쪽 그대로, 0이면 왼쪽 · 'up_side' · 'left' · 'right'). 'up_side' = 위로 가는 옆(오른쪽으로 넘어지면 왼쪽 +).
    'left'·'right' = 늘 그쪽.
    'away'·'up' = 3.6 비교용 옛 이름('away'는 0이면 +, 정면 근처 규칙 없음)."""
    def side(rule):
        if rule in ("current_side", "away", "pan_sign"):
            return pan_lim if pan_now >= 0 else -pan_lim
        if rule in ("up_side", "up"):
            return pan_lim if (up_b is None or up_b[1] >= 0) else -pan_lim
        if rule == "left":
            return pan_lim
        if rule == "right":
            return -pan_lim
        raise ValueError(rule)
    out = {}
    for j, v in spec.items():
        if isinstance(v, str):
            rule = v
            if rule == "current_side" and center_deg is not None and center_rule and abs(pan_now) < center_deg:
                rule = str(center_rule)
            out[j] = side(rule)
        else:
            out[j] = float(v)
    return out


def screen_away(P, sim, prev=None, grid=None, hyst=0.1):
    """넘어진 뒤 계속: 지금 몸통 자세에서 화면 법선의 아래 성분이 가장 작은 목 목표(팬·틸트 격자)를 고른다. 직전 목표보다
    hyst 넘게 나아질 때만 바꾼다(떨지 않게)."""
    d, m = sim.d, sim.m
    Rb = d.xmat[m.body("base_link").id].reshape(3, 3)
    lo_p, hi_p = P.joint_ranges.neck_pan
    lo_t, hi_t = P.joint_ranges.neck_tilt
    grid = grid or [(p_, t_) for p_ in (lo_p, lo_p / 2, 0.0, hi_p / 2, hi_p) for t_ in (lo_t, lo_t / 2, 0.0, hi_t)]

    def down(pan, tilt):
        a, b = math.radians(pan), math.radians(tilt)
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
        n = Rb @ Rz @ Ry @ np.array([1.0, 0.0, 0.0])
        return -float(n[2])
    best = min(grid, key=lambda pt: down(*pt))
    if prev is not None and down(*prev) - down(*best) < hyst:
        return prev
    return best


def fall_run(P, case, reflex=True, sim_cls=None, xml=None, record=False, detect_deg=None, reflex_map=None,
             speed=None, center_rule=None, head_detect_deg=None, limits=False, solref=None):
    """한 번 넘어뜨리기. 기본은 params safety.fall(판정 각·몸 PWM·반사 규칙·정면 근처 규칙·속도). detect_deg·reflex_map
    ('v19' = SPEC v1.9 규칙, 사전 = 직접)·speed('servo_max' = 계단 목표, 'gaze' = neck.gaze 사다리꼴)·center_rule로 바꿔 볼 수 있다.
    head_detect_deg: 목 반사만 이 기울기에서 먼저 시작(몸 PWM은 detect_deg 그대로) — 비교용.
    limits: v0.13(3.7) 밀기 시작부터 정지턱(관절 한계) 힘·가드 접촉 힘의 1 ms 꼭대기·10 ms 평균(stage37.LimitWatch) → 결과 'loads'.
    반환 (결과, sim)."""
    f = P.stage3.head36.fall
    sf = P.safety.fall
    det = float(sf.detect_deg if detect_deg is None else detect_deg)
    if reflex_map is None:
        rmap = {k: dict(v) for k, v in sf.reflex.items()}
    elif reflex_map == "v19":
        rmap = {k: dict(v) for k, v in f.reflex_v19.items()}
    else:
        rmap = reflex_map
    speed = str(sf.speed if speed is None else speed)
    crule = str(sf.center_rule if center_rule is None else center_rule)
    if head_detect_deg is None and "neck_reflex_tilt" in sf:     # v0.12(SPEC v1.12 답 2): 목 반사만 이 기울기에서 먼저
        head_detect_deg = float(sf.neck_reflex_tilt)
    pan_lim = float(P.joint_ranges.neck_pan[1])
    opt = g31.resolve(P, OPTION)
    cls = sim_cls or sv.Sim
    sim = cls(opt["variant"], P, None, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], xml_path=xml or fall_xml(P))
    if solref is not None:                              # v0.13: 관절 한계 구속 시간 상수(stage37._apply_solref)
        from sim.stage3 import stage37 as s37
        s37._apply_solref(sim.m, solref)
    watch = FloorWatch(sim, P)
    prev = sim.on_step                                  # 영상 기록 등 먼저 붙은 것은 이어서 부른다
    lw = None
    if limits:
        from sim.stage3 import stage37 as s37
        lw = s37.LimitWatch(sim, s37.guard_geoms(P, sim.m))

    def both(s_):
        watch(s_)
        if lw is not None:
            lw(s_)
        if prev is not None:
            prev(s_)
    sim.on_step = both
    st = sc.stand_pose(P)
    sim.set_pose(st)
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    hz = P.stage3.policy_hz
    head = {"neck_pan": case["pan"], "neck_tilt": case["tilt"]}
    tg = dict(st)
    for k in range(int(round(float(f.settle_s) * hz))):          # 고개를 돌리고 선다
        tg = dict(st, **head)
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(record)
    b = sim.m.body("base_link").id
    a = math.radians(case["angle_deg"])
    R0 = sim.d.xmat[b].reshape(3, 3)
    Fw = R0 @ np.array([math.cos(a), math.sin(a), 0.0]) * case["impulse_ns"] / float(f.push_s)
    n_push = max(1, int(round(float(f.push_s) * hz)))
    detected, t_det, direction, t_end = False, None, None, None
    soft = float(sf.body_pwm) / float(P.actuators.pwm_full)
    goal, prof, at_det, at_reflex, head_on, rdir = None, None, None, None, False, None
    head_det = det if head_detect_deg is None else float(head_detect_deg)
    body = np.array([not j.startswith("neck") for j in sim.joints])
    last = dict(tg)
    if lw is not None:
        lw.on = True
    for k in range(int(round((3.0 + float(f.after_s)) * hz))):
        sim.d.xfrc_applied[b, :3] = Fw if k < n_push else 0.0
        ang, dname, up_b = _tilt_dir(sim, with_up=True)
        if reflex and not head_on and not rmap.get("continuous") and ang > head_det:      # 목 반사 시작(기본은 판정과 같은 순간)
            head_on, rdir = True, dname
            at_reflex = watch._neck(sim.d)
            pan_now = math.degrees(sim.d.qpos[sim.m.jnt_qposadr[sim.m.joint("neck_pan").id]])
            goal = reflex_targets(dict(rmap[dname]), pan_now, up_b, float(sf.center_deg), crule, pan_lim)
            if speed == "gaze":
                gz = P.neck.gaze
                prof = Profile(gz.v_max_dps, gz.a_max_dps2, 1.0 / hz, {j: float(last.get(j, 0.0)) for j in goal})
            elif speed != "servo_max":
                raise ValueError(speed)
        if not detected and ang > det:
            detected, t_det, direction = True, float(sim.d.time), dname
            watch.t0 = t_det
            at_det = watch._neck(sim.d)
            if reflex:
                sim.pwm_frac[body] = soft
        if detected and reflex and (rmap.get("continuous") or
                                    (rmap.get("continuous_after_s") is not None and sim.d.time - t_det >= float(rmap["continuous_after_s"]))):
            cur = (last.get("neck_pan", 0.0), last.get("neck_tilt", 0.0)) if k and "_away" in last else None
            pt = screen_away(P, sim, cur)
            last = dict(last, neck_pan=pt[0], neck_tilt=pt[1], _away=True)
            t_end = t_det + float(f.after_s)
        if not detected:
            tg = dict(st, **head)
            w.feedback(tg)
            last = tg
        if head_on:
            last = dict(last, **(prof(goal) if prof is not None else goal))
        sim.command({k_: v for k_, v in last.items() if not k_.startswith("_")})
        sim.step_policy(record)
        if t_end is not None and sim.d.time >= t_end:
            break
    d, m = sim.d, sim.m
    Rph = d.geom_xmat[watch.phone].reshape(3, 3)
    screen_down = float(-Rph[2, 0])                    # 화면 법선의 아래 방향 성분(1 = 바닥을 봄)
    hits = watch.phone_hits
    res = {"case": case, "reflex": reflex, "fell": detected, "detect_dir": direction,
           "first_bodies": sorted(watch.first_body.items(), key=lambda kv: kv[1])[:4],
           "phone_hits": hits[:4], "phone_first": hits[0][1] if hits else None,
           "screen_first": bool(hits and hits[0][1] == "screen"),
           "screen_down_end": round(screen_down, 3), "neck_end": {j: round(math.degrees(d.qpos[m.jnt_qposadr[m.joint(j).id]]), 1)
                                                              for j in ("neck_pan", "neck_tilt")},
           "phone_peak_n": watch.phone_probe.summary(), "speed": speed if reflex else None,
           "neck_at_detect": at_det, "neck_at_reflex": at_reflex, "reflex_dir": rdir, "reflex_goal": goal, "at_first_contact": watch.at_first, "at_phone_contact": watch.at_phone,
           "phone_pre_impact_n": round(float(watch.pre_impact), 3), "head_detect_deg": head_det,
           "contact_screen_down_max": None if watch.contact_sd_max is None else round(float(watch.contact_sd_max), 3),
           "screen_first_spec": bool(watch.spec_hits and watch.spec_hits[0][1]), "screen_any_spec": any(h for _, h, _ in watch.spec_hits),
           "after_phone": ({k: round(v, 3) for k, v in watch.win.items()} | {"window_s": watch.win_s}) if watch.at_phone else None}
    if lw is not None:
        res["loads"] = s37.overshoot_gaps(P, lw.summary(float(m.opt.timestep)))
    return res, sim


def _fall_job(args):
    case, reflex = args[:2]
    kw = args[2] if len(args) > 2 else {}
    P = load()
    r, _ = fall_run(P, case, reflex, **kw)
    return r


AWAY = {"front": {"neck_pan": "away", "neck_tilt": -50}, "back": {"neck_pan": 0, "neck_tilt": 20}, "side": {"neck_pan": 0}}
AWAY_UP = {"front": {"neck_pan": "away", "neck_tilt": -50}, "back": {"neck_pan": 0, "neck_tilt": 20}, "side": {"neck_pan": "up", "neck_tilt": 0}}
FALL_VARIANTS = {   # 이름 → (반사 켬, fall_run 덮어쓰기). spec50 = SPEC v1.9 규칙(params stage3.head36.fall.reflex_v19), 3.6 비교 변형은 계단 목표
    "none": (False, {}),
    "spec50": (True, {"reflex_map": "v19"}),
    "spec30": (True, {"detect_deg": 30, "reflex_map": "v19"}),
    "away50": (True, {"reflex_map": AWAY}),                       # 앞으로 넘어지면 고개를 옆(±90°)으로 돌리고 든다
    "away30": (True, {"detect_deg": 30, "reflex_map": AWAY}),
    "awayup50": (True, {"reflex_map": AWAY_UP}),                  # away50 + 옆으로 넘어지면 위로 가는 옆을 본다
    "awayup30": (True, {"detect_deg": 30, "reflex_map": AWAY_UP}),
    "cont50": (True, {"reflex_map": {"continuous": True}}),       # 넘어진 뒤 계속 화면이 가장 위를 보게(팬·틸트 격자)
    "cont30": (True, {"detect_deg": 30, "reflex_map": {"continuous": True}}),
    "hyb50": (True, {"reflex_map": dict(AWAY, continuous_after_s=0.4)}),   # away50 → 0.4초 뒤부터 계속
    "rule": (True, {}),                                           # v0.11 정한 규칙(params safety.fall: 규칙·정면 근처·속도)
}


def fall_table(rows):
    by = {}
    for r in rows:
        b = by.setdefault(r["case"]["dir"], {"fell": 0, "screen_first": 0, "screen_any": 0, "phone_touch": 0, "n": 0})
        b["n"] += 1
        b["fell"] += r["fell"]
        b["screen_first"] += r["screen_first"]
        b["screen_any"] += any(f_ == "screen" for _, f_ in r["phone_hits"])
        b["phone_touch"] += bool(r["phone_hits"])
    tot = {k: sum(v[k] for v in by.values()) for k in ("fell", "screen_first", "screen_any", "phone_touch", "n")}
    return {"by_dir": by, "total": tot}


def falls(P, jobs=8, log=print, variants=None):
    cases = fall_cases(P)
    xml = fall_xml(P)
    names = list(variants or FALL_VARIANTS)
    jobs_ = [(c, FALL_VARIANTS[v][0], dict(FALL_VARIANTS[v][1], xml=xml)) for v in names for c in cases]
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_fall_job, jobs_))
    out = {"cases": cases, "variants": {}}
    for i, v in enumerate(names):
        rows = res[i * len(cases):(i + 1) * len(cases)]
        out["variants"][v] = {"table": fall_table(rows), "rows": rows}
        t = out["variants"][v]["table"]["total"]
        log(f"{v}: 넘어짐 {t['fell']}/{t['n']}, 폰이 바닥에 닿음 {t['phone_touch']}, 화면이 먼저 {t['screen_first']}, 화면이 닿음 {t['screen_any']}")
    return out


# ================================================================ 모두
def run_all(jobs=8, log=print):
    P = load()
    t0 = time.time()
    res = {"option": OPTION, "volts": float(P.actuation.judge_voltage), "phone_mass_g": float(P.phone.mass_max),
           "phone_size": list(P.phone.envelope_max), "pull_off_min_n": float(P.head.pull_off_min_n)}
    res["neck_static"] = neck_static(P)
    log(f"[{time.time() - t0:5.0f}s] 정적 목 토크 {res['neck_static']}")
    motions = list(P.stage3.head36.motions)
    walks = [(s, False) for s in P.stage3.head36.walks] + [("fwd_10", True)]
    with ProcessPoolExecutor(jobs) as ex:
        res["head_motions"] = dict(ex.map(_head_job, [(mname, True) for mname in motions]))
        res["head_reference_steps"] = dict(ex.map(_head_job, [(mname, False) for mname in P.stage3.head36.reference_steps]))
        log(f"[{time.time() - t0:5.0f}s] 고개 동작 끝")
        res["walks"] = dict(ex.map(_walk_job, walks))
        log(f"[{time.time() - t0:5.0f}s] 걷기 끝")
    res["falls"] = falls(P, jobs, log)
    worst = max([(v["phone"]["worst_n"], f"고개 {k}") for k, v in res["head_motions"].items()] +
                [(v["phone"]["worst_n"], f"걷기 {k}") for k, v in res["walks"].items() if v.get("phone")])
    res["phone_worst"] = {"n": worst[0], "where": worst[1], "x3": round(3 * worst[0], 2),
                          "pass": bool(3 * worst[0] < float(P.head.pull_off_min_n))}
    neck_ok = all(v["neck"][j]["peak"] < v["neck"][j]["peak_lim"] and
                  (v["neck"][j].get("rms60", v["neck"][j]["rms"]) <= v["neck"][j]["rms_lim"])
                  for v in res["head_motions"].values() for j in v["neck"]) and \
        all(v["neck"][j]["peak"] < v["neck"][j]["peak_lim"] and v["neck"][j]["rms"] <= v["neck"][j]["rms_lim"]
            for v in res["walks"].values() if v.get("neck") for j in v["neck"])
    res["neck_pass"] = bool(neck_ok)
    res["fall_pass"] = res["falls"]["variants"]["rule"]["table"]["total"]["screen_first"] == 0   # v0.11 정한 규칙(safety.fall)이 기준
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(_clean(res), ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"[{time.time() - t0:5.0f}s] 끝: 폰 최대 {res['phone_worst']}, 목 {neck_ok}, 넘어짐 화면 먼저 0: {res['fall_pass']}")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("all", "fall"))
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    if a.what == "all":
        run_all(a.jobs)
    else:
        P = load()
        r = falls(P, a.jobs)
        OUT.parent.mkdir(parents=True, exist_ok=True)
        (OUT.parent / "stage36_falls.json").write_text(json.dumps(_clean(r), ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
