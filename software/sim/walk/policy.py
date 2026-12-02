"""학습한 보행 정책을 설계 환경의 CPU 시뮬에서 돌린다(보행 연구 W2 평가).

정책 파일은 sim/walk/rl/export.py가 만든 policy.npz·policy.json(가중치 + 관측·행동 설명)이다. torch 없이 numpy로 계산한다 — OpenCR의
계산과 같은 꼴이다. 관측은 학습 환경(sim/walk/rl/env.py·mdp.py)과 같은 순서·같은 식으로 만든다.

    python -m sim.walk.policy out/rl/B3_flat_R3_s1 --vx 0.2        # 한 번 걸어 지표 출력
"""
from __future__ import annotations

import argparse
import json
import math
import os
import zlib
from pathlib import Path

import mujoco
import numpy as np

from cad import ROOT
from sim import walk
from sim.walk import metrics
from sim.walk.policy_net import Policy
from sim.walk.record import Recorder
from sim.walk.servo import WalkSim

GRAV = 9.81



def step_time(v: float, leg: float, human: dict) -> float:
    vv = max(v, 0.02)
    s = 0.5 * human["a"] * (vv * vv / (GRAV * leg)) ** human["b"] * leg
    return min(max(s / vv, 0.2), 0.6)


class Runner:
    """정책 + WalkSim. 서보 묶음·전압·모델 파일(학습용 또는 판정 모델)을 바꿔 가며 같은 정책을 잰다."""

    def __init__(self, run, servo_set=None, volts=None, xml_path=None, rand=None, backlash_deg=0.0, option=None, hip_roll_scale=None, speed_limit=None,
                 target_margin=None, estimator=None, monitor=None):
        """monitor: True면 자기 충돌 감시(sim.collision.monitor — SPEC 6장)를 물린다: 목표 자세에서 부품 상자끼리 여유 안이면 그 목표를 버리고
        직전 목표를 유지한다(펌웨어가 하는 대로). None이면 환경 변수 WALK_MONITOR=1을 본다(평가 묶음을 감시를 물려 돌릴 때). 버린 횟수는 monitor_row().
        estimator: None이면 정책 입력의 포획점 칸을 시뮬 참값으로 준다(학습·지금까지의 평가와 같다). 사전(빈 사전도 된다)이면 실물처럼
        추정기(sim.walk.estimator.CapEstimator — 서보 관절 각 + IMU)로 낸다. 열쇠: att_bias_deg (roll, pitch) = IMU 기울기의 치우침(°),
        imu_bias = 무작위 실행마다 IMU 치우침을 뽑는다(randomize.imu_bias의 범위), imu_obs = 자이로·중력 방향 칸도 그 IMU 값으로(기본 True),
        capture = "truth"면 포획점 칸만 참값으로 둔다(IMU 치우침만의 영향을 볼 때), accel = False면 가속도계 없이 다리 기구학만,
        imu_pos_err_mm = 실제 IMU 칩이 추정기가 아는 자리에서 벗어난 만큼(mm — 민감도), cap_bias_mm (x, y) = 포획점 칸에 더하는 일정한 치우침(mm),
        cap_bias_rand_mm (x, y) = 무작위 실행마다 그 범위에서 뽑는 일정한 치우침(민감도 — 추정기가 모르는 무게중심 오차·IMU 기울기 치우침이 이렇게 나타난다),
        그 밖은 추정기 값(stance_sigma_mm·stance_sigma_v·vel_tau_s·imu_pos_mm)."""
        self.pol = Policy(run)
        sp = self.spec = self.pol.spec
        P = walk.robot_params()
        C = walk.cfg()
        option = option or sp["option"]
        from sim.stage3.gate31 import resolve
        opt = resolve(P, option)
        xml = xml_path or ROOT / "software" / "sim" / "mjcf" / f"robot_walk_{sp['foot']}_cpu.xml"
        self.sim = WalkSim(opt["variant"], P, rand, volts=volts, kinds=opt["kinds"], xml_path=xml,
                           servo_set=servo_set or sp.get("servo_set") or C["servo_model"]["default_set"], backlash_deg=backlash_deg)
        sim = self.sim
        # 질량·회전자 관성을 모델을 읽은 뒤에 바꿨으므로(무작위화의 머리 질량, 서보 묶음의 회전자 관성) 거기서 나오는 상수를 다시 계산한다 — 학습 환경(mjlab)도
        # 무작위화 뒤에 같은 일을 한다. 빼면 body_subtreemass가 예전 값이라 subtree_com(관측의 무게중심)이 세계 원점 쪽으로 질량 비만큼 줄어든다:
        # 머리 질량 −20%면 약 3%, 2 m 걸으면 6 cm — 걸어갈수록 포획점 관측이 어긋나 정책이 넘어진다(2026-11-15 무작위 평가에서 찾음).
        mujoco.mj_setConst(sim.m, sim.d)
        sim.policy_dt = 1.0 / sp["policy_hz"]
        sim.hold_target = True                              # 학습 환경처럼 목표를 다음 명령까지 그대로 둔다(한 주기 동안 잇지 않는다)
        k = float(sp.get("hip_roll_scale", 1.0) if hip_roll_scale is None else hip_roll_scale)
        if k != 1.0:                                         # 가설 H5: 고관절 롤 토크 한계 배율(학습 때와 같게)
            for i, j in enumerate(sim.joints):
                if j.endswith("hip_roll"):
                    for name in ("cap", "tau_wmax", "brake", "cur_lim"):
                        getattr(sim.law, name)[i] *= k
        # 조건 B2는 서보 속도 한계 없이 배운 정책이다 — 제 조건의 물리(어느 속도에서나 낮은 속도 상한까지)에서 돌린다. speed_limit=True를 주면
        # 실물 한계(B3와 같은 서보)에서 돌려 '한계 없이 배운 정책이 실물 서보에서 어떻게 되는가'를 본다.
        self.speed_limit = bool(sp.get("cond") != "B2" if speed_limit is None else speed_limit)
        if not self.speed_limit:
            law = sim.law
            law.w_cap = np.full_like(law.w_cap, 1.0e6)
            law.w_max = np.full_like(law.w_max, 2.0e6)
            law.tau_wmax = law.cap.copy()
            law.brake = law.cap.copy()
        m = sim.m
        self.pj = [sim.joints.index(j) for j in sp["policy_joints"]]                    # 관측의 관절 순서
        self.aj = [sim.joints.index(j) for j in sp.get("action_joints", sp["policy_joints"])]   # 행동의 관절 순서
        self.n_act = int(dict((o[0], o[1]) for o in sp["obs"])["action"])               # 행동 칸 수(관절 + 걸음 주기 1 — 첫 시험 학습은 관절만)
        self.dmax = float(sp["rate_limit"]) / sp["policy_hz"] if sp.get("rate_limit") else None
        self.default = np.array([sp["default_pose"][j] for j in sim.joints])
        # 관절 목표 여유(평가용 — 실물에서 목표 범위를 좁혀 정지턱 접촉을 피하는 대책을 가늠한다): {"hip_pitch": (아래쪽 여유°, 위쪽 여유°)}.
        # 이름 끝이 맞는 관절의 명령 범위를 그만큼 좁힌다. 없으면 명령 범위 그대로(학습 때와 같다)
        self.t_lo, self.t_hi = np.array(sim.lo, float).copy(), np.array(sim.hi, float).copy()
        for tail, (m_lo, m_hi) in (target_margin or {}).items():
            for i, j in enumerate(sim.joints):
                if j.endswith(tail):
                    self.t_lo[i] += math.radians(m_lo)
                    self.t_hi[i] -= math.radians(m_hi)
        self.root = m.body("base_link").id
        self.imu = m.site("imu").id
        self.sole = {s: m.site(f"{s}_foot__sole").id for s in ("l", "r")}
        self.jac = np.zeros((3, m.nv))
        self.om = math.sqrt(GRAV / float(sp.get("com_h", 0.205)))
        if estimator is None and os.environ.get("WALK_ESTIMATOR"):       # 평가 묶음(sim.walk.w2)을 추정기로 돌릴 때: WALK_ESTIMATOR='{"imu_bias": true}'
            estimator = json.loads(os.environ["WALK_ESTIMATOR"])
        if monitor is None:
            monitor = os.environ.get("WALK_MONITOR", "") not in ("", "0")
        self.mon = None
        if monitor:                                          # 펌웨어 코드(firmware/core/monitor.cpp — 파이썬 기준과 같은 답, 0.06 ms)로, 빌드할 수 없으면 파이썬 기준(20 ms)
            try:
                from sim.sil.lib import Core
                core = Core()
                od = core.order(self.sim.joints)
                self.mon = lambda deg, _c=core, _od=od, _J=list(self.sim.joints): _c.monitor_check(np.radians([deg[_J[i]] for i in _od]))[0] != -1
            except Exception:
                from sim.collision.monitor import FastMonitor
                fm = FastMonitor()
                self.mon = lambda deg, _m=fm: bool(_m.check_fast(deg))
        self.mon_n = self.mon_hit = 0
        self.mon_last = None
        self.est, self.est_cfg = None, dict(estimator or {})
        self.imu_b = np.zeros(5)                             # IMU 치우침(roll, pitch rad · 자이로 rad/s 3)
        self.cap_b = np.asarray(self.est_cfg.get("cap_bias_mm", (0.0, 0.0)), float) / 1000.0      # 포획점 칸의 일정한 치우침(m, 몸이 보는 쪽 x·y)
        if self.est_cfg.get("cap_bias_rand_mm") and rand:
            g = np.random.default_rng(zlib.crc32(("cap" + json.dumps(rand, sort_keys=True, default=str)).encode()))
            self.cap_b = self.cap_b + g.uniform(-1.0, 1.0, 2) * np.asarray(self.est_cfg["cap_bias_rand_mm"], float) / 1000.0
        if estimator is not None:
            from sim.walk.estimator import AccelSim, CapEstimator, imu_pos
            self.est = CapEstimator(sp["foot"], self.om, sim.policy_dt, list(sim.joints), self.est_cfg)
            self.acc = AccelSim(m, imu_pos(self.est_cfg) + np.asarray(self.est_cfg.get("imu_pos_err_mm", (0.0, 0.0, 0.0)), float) / 1000.0, sim.policy_dt)
            b = self.est_cfg.get("att_bias_deg")
            if b is not None:
                self.imu_b[:2] = np.radians(b)
            elif self.est_cfg.get("imu_bias") and rand:      # 무작위 실행: 실행마다 상수 치우침을 뽑는다(학습 때와 같은 범위 — randomize.imu_bias)
                Z = C["randomize"]["imu_bias"]
                g = np.random.default_rng(zlib.crc32(json.dumps(rand, sort_keys=True, default=str).encode()))     # 실행마다 같은 값(파이썬 hash는 프로세스마다 다르다)
                self.imu_b[:2] = g.uniform(-Z["tilt"], Z["tilt"], 2)
                self.imu_b[2:] = g.uniform(-Z["gyro"], Z["gyro"], 3)
        self.ref = None                                     # 조건 B1: ZMP 참조 동작 표(행동은 참조 자세에 더하는 잔차, 걸음 시간은 참조의 것)
        if sp.get("ref"):
            z = np.load(Path(run) / sp["ref"])
            cols = [list(z["joints"]).index(j) for j in sp["action_joints"]]
            self.ref = {"q": z["q"][:, :, cols], "stand": z["stand"][cols], "v": z["speeds"], "T": float(z["T"]), "phase0": float(z["phase0"])}

    def ref_pose(self, cmd) -> np.ndarray:
        r = self.ref
        if float(np.linalg.norm(cmd[:2])) + float(self.spec.get("wz_arm", 0.1)) * abs(float(cmd[2])) <= float(self.spec.get("stand_cmd", 0.03)):
            return r["stand"]
        v = float(np.clip(cmd[0], r["v"][0], r["v"][-1]))
        i1 = int(np.clip(np.searchsorted(r["v"], v, side="right"), 1, len(r["v"]) - 1))
        i0 = i1 - 1
        a = (v - r["v"][i0]) / (r["v"][i1] - r["v"][i0])
        N = r["q"].shape[1]
        x = ((self.phase - r["phase0"]) % 1.0) * N
        k0 = int(math.floor(x)) % N
        k1, b = (k0 + 1) % N, x - math.floor(x)
        q = lambda i: (1 - b) * r["q"][i, k0] + b * r["q"][i, k1]
        return (1 - a) * q(i0) + a * q(i1)

    def reset(self):
        sim = self.sim
        sim.set_pose({j: math.degrees(v) for j, v in zip(sim.joints, self.default)})
        self.a1 = np.zeros(self.n_act)
        self.a2 = np.zeros(self.n_act)
        self.goal = self.default[self.aj].copy()           # 지난 위치 목표(변화율 제한의 기준)
        self.phase = 0.0
        self.stop_left = 0.0
        self.mon_n = self.mon_hit = 0
        self.mon_last = None
        if self.est is not None:
            self.est.reset()
            self.acc.reset()

    def step(self, cmd, act=None):
        """정책 한 걸음(20 ms): 관측 → 행동 → 위치 목표(변화율 제한) → 물리 → 위상. act를 주면 정책 대신 그 행동을 쓴다(대조용)."""
        sim, sp = self.sim, self.spec
        if act is None:
            act = self.pol.act(self.obs(cmd))
        nj = len(self.aj)
        base = self.default[self.aj] if self.ref is None else self.ref_pose(cmd)
        want = base + sp["action_scale"] * act[:nj]
        if self.dmax is not None:
            want = np.clip(np.clip(want, self.goal - self.dmax, self.goal + self.dmax), self.t_lo[self.aj], self.t_hi[self.aj])   # 변화율 제한 → 명령 범위(target_margin만큼 좁힌 것)
        tgt = self.default.copy()
        tgt[self.aj] = want
        deg = {j: math.degrees(v) for j, v in zip(sim.joints, tgt)}
        if self.mon is not None:                               # 자기 충돌 감시: 걸리면 그 목표를 버리고 직전 목표 유지(변화율 제한도 보낸 목표에서 잇는다)
            self.mon_n += 1
            if self.mon_last is not None and self.mon(deg):
                self.mon_hit += 1
                deg, want = self.mon_last
            else:
                self.mon_last = (deg, want)
        self.goal = want
        sim.command(deg)
        sim.step_policy(True)
        self.a2, self.a1 = self.a1, act
        gs = float(np.linalg.norm(cmd[:2])) + float(sp.get("wz_arm", 0.1)) * abs(float(cmd[2]))      # 걸음 박자에 쓰는 속도
        stepping = gs > float(sp.get("stand_cmd", 0.03))
        if float(sp.get("stop_s", 0.0)) > 0:                    # 멈춤 걸음: 서기 명령이 온 뒤에도 stop_s 동안은 걸음 박자를 이어 간다(학습 환경과 같게)
            self.stop_left = float(sp["stop_s"]) if stepping else max(0.0, self.stop_left - sim.policy_dt)
            stepping = stepping or self.stop_left > 0
        if stepping:
            ps = 1.0 + float(sp.get("period_range", 0.0)) * math.tanh(float(act[nj])) if len(act) > nj else 1.0
            self.T = step_time(gs, sp["leg_m"], sp["human"]) * ps if self.ref is None else self.ref["T"]
            self.phase = (self.phase + sim.policy_dt / (2.0 * self.T)) % 1.0
        return act

    def monitor_row(self) -> dict:
        """감시를 물렸을 때: 버린 목표의 비율(평가 행에 붙인다). 물리지 않았으면 빈 사전."""
        if self.mon is None:
            return {}
        return {"monitor_blocked": int(self.mon_hit), "monitor_blocked_ratio": round(self.mon_hit / max(1, self.mon_n), 5)}

    def obs(self, cmd) -> np.ndarray:
        sim, m, d = self.sim, self.sim.m, self.sim.d
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        Rb = d.xmat[self.root].reshape(3, 3)
        Rs = d.site_xmat[self.imu].reshape(3, 3)
        gyro = Rs.T @ (Rb @ d.qvel[3:6])                                   # 자유 관절의 각속도는 몸 좌표 → 세계 → IMU 자리 좌표
        grav = Rb.T @ np.array([0.0, 0.0, -1.0])
        q = d.qpos[sim.qadr] - self.default
        qd = d.qvel[sim.vadr]
        mujoco.mj_jacSubtreeCom(m, d, self.jac, self.root)
        com, vel = d.subtree_com[self.root][:2], (self.jac @ d.qvel)[:2]
        xi = com + vel / self.om
        fwd = Rb[:, 0]
        h = math.atan2(fwd[1], fwd[0])
        c, s = math.cos(h), math.sin(h)
        cap = []
        for side in ("l", "r"):
            v = xi - d.site_xpos[self.sole[side]][:2]
            cap += [c * v[0] + s * v[1], -s * v[0] + c * v[1]]
        p = 2 * math.pi * self.phase
        self.cap_true = np.array(cap)
        if self.est is not None:                               # 실물처럼: 서보가 읽은 관절 각과 IMU만으로
            roll, pitch, w = sim.imu()
            roll, pitch, w = roll + self.imu_b[0], pitch + self.imu_b[1], w + self.imu_b[2:]
            dv = self.acc.step(d, roll, pitch) if self.est_cfg.get("accel", True) else None      # 가속도계가 잰 속도 변화(한 주기)
            est = self.est.update(sim.joint_angles(), roll, pitch, w, dv)
            self.cap_est = est                                 # 추정 값(살펴보기용 — capture = "truth"여도 남긴다)
            if self.est_cfg.get("capture") != "truth":
                cap = est
            cap = np.asarray(cap, float) + np.tile(self.cap_b, 2)
            if self.est_cfg.get("imu_obs", True):
                gyro = w
                grav = np.array([math.sin(pitch), -math.cos(pitch) * math.sin(roll), -math.cos(pitch) * math.cos(roll)])      # 몸통 좌표에서 본 아래 방향
        return np.concatenate([gyro, grav, q[self.pj], 0.1 * qd[self.pj], self.a1, self.a2, cmd, [math.sin(p), math.cos(p)], 10.0 * np.array(cap)])

    def run(self, vx=0.2, vy=0.0, wz=0.0, seconds=12.0, every=None, phone=False, on_start=None, ramp_s=1.0, cmd_fn=None, stop_when_fallen=True):
        """명령 속도로 seconds 동안 걷는다. 처음 ramp_s 동안 명령을 0에서 올린다. cmd_fn(t) → (vx, vy, wz)를 주면 그 명령(속도 단계 등)을 쓴다.
        → (넘어지지 않음, GaitLog). 정책 주기마다의 몸통 자세는 self.trace(시각, x, y, yaw, roll, pitch)에 남는다."""
        sim, sp = self.sim, self.spec
        C = walk.cfg()
        self.reset()
        rec = Recorder(sim, every=int(C["metrics"]["record_every"] if every is None else every), phone=phone, chain=sim.on_step)
        sim.on_step = rec
        if on_start is not None:
            on_start(sim, self)
        dt = sim.policy_dt
        n = int(round(seconds / dt))
        ok = True
        self.trace = []
        self.fell_at = None
        t0 = sim.d.time
        for k in range(n):
            a = min(1.0, (k * dt) / max(ramp_s, 1e-6))
            cmd = np.array([vx, vy, wz]) if cmd_fn is None else np.asarray(cmd_fn(k * dt), float)
            self.step(cmd * a)
            R = sim.d.xmat[self.root].reshape(3, 3)
            roll, pitch, _w = sim.imu()
            self.trace.append((sim.d.time - t0, float(sim.d.qpos[0]), float(sim.d.qpos[1]), math.atan2(R[1, 0], R[0, 0]), roll, pitch))
            if sim.fallen():
                ok = False
                self.fell_at = sim.d.time - t0
                if stop_when_fallen:
                    break
        lg = rec.log(C["robot"]["leg_m"])
        lg.meta.update({"cmd": [vx, vy, wz], "run": sp["run"], "t0": t0})
        self.rec = rec
        return ok, lg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--vx", type=float, default=0.2)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--set", default=None)
    a = ap.parse_args()
    r = Runner(a.run, servo_set=a.set)
    ok, lg = r.run(a.vx, seconds=a.seconds, phone=True)
    m = metrics.analyze(lg, walk.cfg()["metrics"])
    m.pop("servo", None)
    print("넘어지지 않음" if ok else "넘어짐", {k: (round(v, 4) if isinstance(v, float) else v) for k, v in m.items()})


if __name__ == "__main__":
    main()
