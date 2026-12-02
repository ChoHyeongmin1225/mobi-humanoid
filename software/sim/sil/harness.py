"""펌웨어를 MuJoCo에 붙여 돌린다(SIL, 단계 4-1) — PC용으로 빌드한 펌웨어 코어(out/sil/libfw.so)가 가짜 보드(HAL)를 통해
패킷 단위 가짜 서보 버스(sim/sil/bus.py) ↔ 보행 시뮬(WalkSim: 서보 모델 + 판정 모델)과 주고받는다.

- SimPlant: 서보의 움직임 = WalkSim을 물리 한 걸음(1 ms)씩. 버스 시계가 가는 만큼 물리가 따라간다(통신에 걸리는 시간이 그대로 지연이 된다).
  IMU는 칩 자리(params/walk.yaml estimator.imu_pos_mm)의 각속도와 가속도계 값(지난번 읽은 뒤의 평균)을 기판 좌표로 준다.
- Phone: 폰(또는 PC 시험 도구) 쪽 — 프레임을 만들어 보내고(HEARTBEAT 5 Hz 등) STATE·EVENT를 풀어 모은다. UART 틀은 여기서 따로 구현했다(펌웨어와 서로 확인).
- Sil: 위 셋 + 펌웨어 한 벌. run(초)로 굴린다.

    from sim.sil.harness import Sil
    s = Sil()                       # 이름값 모델, 서기 자세로 손에 들린 채 시작
    s.phone.set_mode("STAND"); s.run(5.0)
    s.phone.set_mode("WALK"); s.phone.walk(0.2); s.run(8.0)
"""
from __future__ import annotations

import ctypes as C
import math

import mujoco
import numpy as np
import yaml

from bench.servo_bus import crc16
from cad import ROOT
from sim.sil import gen
from sim.sil.bus import SimBus
from sim.sil.lib import Board, Core

GRAV = 9.81
ACT = ("IDLE", "MOVE", "HOLD", "WALK", "STOPPING", "FROZEN", "FALLEN", "SHUTDOWN", "DEBUG")
PROTO = yaml.safe_load((ROOT / "software" / "protocol" / "ble.yaml").read_text(encoding="utf-8"))
MSG = {k: int(v[0]) for k, v in PROTO["messages"].items()}
EVENT = {int(v): k for k, v in PROTO["events"].items()}
GESTURE = {k: int(v["id"]) for k, v in yaml.safe_load((ROOT / "software" / "protocol" / "gestures.yaml").read_text(encoding="utf-8"))["gestures"].items()}
GEST_RESULT = tuple(k.lower() for k, _v in sorted(PROTO["gesture_results"].items(), key=lambda kv: kv[1]))      # EVENT GESTURE_DONE arg의 윗바이트 — done · refused · aborted


class SimPlant:
    tap = None                                               # 물리 걸음마다 tap(sim) — 영상 찍을 때만 건다(sim.sil.video)

    def __init__(self, sim, fw_joints, imu_pos, mount, tilt_bias=(0.0, 0.0), gyro_bias=(0.0, 0.0, 0.0), accel_bias=(0.0, 0.0, 0.0), servo_delay_s=0.0,
                 imu_noise_deg=0.0, seed=0, hand=True):
        """sim: WalkSim(자세를 놓은 뒤). tilt_bias: IMU가 몸통에 (roll, pitch) rad만큼 기울어 붙은 것으로 — 펌웨어가 아는 기울기가 그만큼 어긋난다.
        servo_delay_s: 서보가 새 목표를 받은 뒤 따르기 시작할 때까지의 지연(버스·계산 시간은 따로 흐른다 — 평가의 무작위 지연과 맞출 때).
        imu_noise_deg: IMU 잡음(3단계 게이트의 값 — 각속도에 그만큼의 rad/s, 가속도계에 그 기울기만큼의 g).
        hand: 처음에는 사람이 몸통을 잡고 있다(자리·자세를 지키는 무른 되먹임 힘) — 펌웨어가 일어서서 버티기 시작하면 Sil.run이 놓는다(release_hand)."""
        self.sim = sim
        self.idx = np.array([sim.joints.index(j) for j in fw_joints])
        sim.policy_dt = sim.dt                               # step_policy 한 번 = 물리 한 걸음
        sim.hold_target = True
        self.t0 = float(sim.d.time)
        self.root = sim.m.body("base_link").id
        self.r_imu = np.asarray(imu_pos, float)
        cr, sr, cp, sp = math.cos(tilt_bias[0]), math.sin(tilt_bias[0]), math.cos(tilt_bias[1]), math.sin(tilt_bias[1])
        tilt = np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]])
        self.to_board = np.asarray(mount, float).T @ tilt.T    # 몸통 좌표 → (기울어 붙은) 기판 좌표
        self.gyro_bias, self.accel_bias = np.asarray(gyro_bias, float), np.asarray(accel_bias, float)
        n = len(fw_joints)
        self.torque = np.zeros(n, bool)
        self.pwm = np.ones(n)
        self.held = np.ones(n, bool)                         # 펌웨어가 토크를 켜기 전: 손으로 잡고 있는 것처럼 처음 자세를 지킨다
        self.temp = np.full(n, 30.0)
        self.volts = None                                    # None이면 시뮬 전압
        self._acc = np.zeros(3)
        self._gyr = np.zeros(3)
        self._n = 0
        self._v_prev = self._imu_vel()
        self._qt = None
        self.delay = float(servo_delay_s)
        self.noise = math.radians(float(imu_noise_deg))
        self.rng = np.random.default_rng(int(seed))
        self.hand_on = bool(hand)
        self._hand = (sim.d.xpos[self.root].copy(), sim.d.xquat[self.root].copy(), float(sim.m.body_subtreemass[self.root]) * GRAV)
        self._due = []                                       # [(시각, 관절, 목표)] — 지연된 목표
        self.on_step = None                                  # 물리 걸음마다 on_step(sim)
        self.record = False                                  # True면 물리 걸음마다 서보 토크·각을 적는다(sim.torques() — 토크 게이트 계산용)

    def _imu_vel(self):
        d = self.sim.d
        R = d.xmat[self.root].reshape(3, 3)
        return d.qvel[0:3] + np.cross(R @ d.qvel[3:6], R @ self.r_imu)

    def _step(self):
        sim = self.sim
        while self._due and self._due[0][0] <= sim.d.time + 1e-12:
            _t, i, v = self._due.pop(0)
            sim.target[i] = v
        if self.hand_on:                                     # 잡고 있는 손: 몸통의 자리와 자세를 무르게 지킨다(무게의 일부를 받친다)
            d_ = sim.d
            p0, q0, _mg = self._hand
            vel, w = np.zeros(6), np.zeros(3)
            mujoco.mj_objectVelocity(sim.m, d_, mujoco.mjtObj.mjOBJ_BODY, self.root, vel, 0)
            mujoco.mju_subQuat(w, q0, d_.xquat[self.root])
            R_ = d_.xmat[self.root].reshape(3, 3)
            d_.xfrc_applied[self.root, :3] = 300.0 * (p0 - d_.xpos[self.root]) - 20.0 * vel[3:]
            d_.xfrc_applied[self.root, 3:] = R_ @ (10.0 * w) - 0.5 * vel[:3]
        sim.step_policy(self.record)
        d = sim.d
        R = d.xmat[self.root].reshape(3, 3)
        v = self._imu_vel()
        self._acc += R.T @ ((v - self._v_prev) / sim.dt + np.array([0.0, 0.0, GRAV]))    # 가속도계: 가만히 있으면 위쪽 +g
        self._gyr += d.qvel[3:6]
        self._n += 1
        self._v_prev = v
        if self.on_step is not None:
            self.on_step(sim)
        if SimPlant.tap is not None:                         # 영상용(sim.sil.video) — 시나리오의 on_step과 따로 돈다
            SimPlant.tap(sim)

    def advance_to(self, t: float):
        d = self.sim.d
        while d.time - self.t0 < t - 1e-9:
            self._step()

    # ---- 서보(sim.sil.bus가 부른다)
    def _drive(self, j):
        i = self.idx[j]
        self.sim.pwm_frac[i] = 1.0 if self.held[j] else (self.pwm[j] if self.torque[j] else 0.0)

    def set_goal(self, j, rad):
        if not self.held[j]:
            i = self.idx[j]
            v = min(max(rad, self.sim.lo[i]), self.sim.hi[i])
            if self.delay > 0:
                self._due.append((self.sim.d.time + self.delay, i, v))
            else:
                self.sim.target[i] = v
        self._goal = getattr(self, "_goal", {})
        self._goal[j] = rad

    def set_torque(self, j, on):
        self.torque[j] = bool(on)
        if on and self.held[j]:                              # 펌웨어가 잡았다 — 손을 뗀다
            self.held[j] = False
            g = getattr(self, "_goal", {}).get(j)
            if g is not None:
                i = self.idx[j]
                self.sim.target[i] = min(max(g, self.sim.lo[i]), self.sim.hi[i])
        self._drive(j)

    def set_pwm(self, j, frac):
        self.pwm[j] = frac
        self._drive(j)

    def release_hand(self):
        """몸통을 잡은 손을 놓는다."""
        if self.hand_on:
            self.hand_on = False
            self.sim.d.xfrc_applied[self.root, :] = 0.0

    def release(self):
        """손을 뗀다(펌웨어가 토크를 켜지 않았어도) — 전원이 꺼진 로봇처럼."""
        self.release_hand()
        self.held[:] = False
        for j in range(len(self.idx)):
            self._drive(j)

    def sample(self, j):
        sim = self.sim
        if self._qt != sim.d.time:
            self._qt, self._q = sim.d.time, sim.joint_angles()
        i = self.idx[j]
        return float(self._q[i]), float(sim.d.qvel[sim.vadr[i]]), float(sim.volts if self.volts is None else self.volts), float(self.temp[j])

    def imu(self):
        if not self._n:
            return None
        g = self.to_board @ (self._gyr / self._n) + self.gyro_bias
        a = self.to_board @ (self._acc / self._n) + self.accel_bias
        if self.noise:
            g = g + self.rng.normal(0.0, self.noise, 3)
            a = a + self.rng.normal(0.0, self.noise * GRAV, 3)
        self._acc[:] = 0.0
        self._gyr[:] = 0.0
        self._n = 0
        return g, a


class Phone:
    """폰 쪽: 프레임 만들기·풀기, 하트비트."""

    def __init__(self, board: Board):
        self.board = board
        self.seq = 0
        self.rx = bytearray()
        self.states, self.events, self.info = [], [], None
        self.heartbeat_hz = 5.0
        self._next_hb = 0.0
        self.alive = True                # False면 하트비트를 보내지 않는다(BLE 끊김)
        self._walk = None                # (vx, vy, wz) — 주기적으로 다시 보낸다(20 Hz)
        self._next_walk = 0.0

    def send(self, name: str, payload: bytes = b""):
        self.seq = (self.seq + 1) & 0xFFFF
        frame = bytes([PROTO["version"], MSG[name], self.seq & 0xFF, self.seq >> 8]) + payload
        c = crc16(frame)
        self.board.link_in += bytes([0xAA, 0x55, len(frame)]) + frame + bytes([c & 0xFF, c >> 8])

    def set_mode(self, mode):
        self.send("SET_MODE", bytes([PROTO["modes"][mode] if isinstance(mode, str) else int(mode)]))

    def walk(self, vx=0.0, vy=0.0, wz=0.0):
        self._walk = (vx, vy, wz)

    def gaze(self, pan_deg, tilt_deg, speed_dps=0):
        self.send("GAZE", int(round(pan_deg * 100)).to_bytes(2, "little", signed=True) + int(round(tilt_deg * 100)).to_bytes(2, "little", signed=True) + bytes([int(speed_dps)]))

    def gesture(self, name, side=0, speed=0):
        """몸짓: name = protocol/gestures.yaml의 이름(또는 번호), side 0 두 팔 · 1 오른팔 · 2 왼팔, speed %(0 = 100)."""
        self.send("GESTURE", bytes([GESTURE[name] if isinstance(name, str) else int(name), int(side), int(speed)]))

    def gesture_results(self):
        """받은 GESTURE_DONE을 [(시각, 번호, 'done'·'refused'·'aborted')]로."""
        return [(e["t"], e["arg"] & 0xFF, GEST_RESULT[min(e["arg"] >> 8, 2)]) for e in self.events if e["name"] == "GESTURE_DONE"]

    def stop(self, level=0):
        self.send("STOP", bytes([level]))

    def joint_debug(self, q_deg):
        self.send("JOINT_DEBUG", b"".join(int(round(v * 100)).to_bytes(2, "little", signed=True) for v in q_deg))

    def tick(self, t: float):
        if self.alive and t >= self._next_hb:
            self.send("HEARTBEAT")
            self._next_hb = t + 1.0 / self.heartbeat_hz
        if self.alive and self._walk is not None and t >= self._next_walk:
            vx, vy, wz = self._walk
            self.send("WALK", b"".join(int(round(v * 1000)).to_bytes(2, "little", signed=True) for v in (vx, vy, wz)))
            self._next_walk = t + 0.05
        self._parse(t)

    def _parse(self, t):
        self.rx += self.board.link_out
        self.board.link_out.clear()
        b = self.rx
        while True:
            i = b.find(b"\xaa\x55")
            if i < 0:
                del b[:max(0, len(b) - 1)]
                return
            if len(b) < i + 3:
                return
            n = b[i + 2]
            if len(b) < i + 5 + n:
                return
            frame, c = bytes(b[i + 3:i + 3 + n]), b[i + 3 + n] | (b[i + 4 + n] << 8)
            del b[:i + 5 + n]
            assert crc16(frame) == c and frame[0] == PROTO["version"], "보드가 보낸 프레임이 깨졌다"
            typ, p = frame[1], frame[4:]
            i16 = lambda k: int.from_bytes(p[k:k + 2], "little", signed=True)
            if typ == MSG["STATE"]:
                self.states.append({"t": t, "mode": p[0], "flags": p[1] | (p[2] << 8), "batt_mv": p[3] | (p[4] << 8), "roll": i16(5) / 100, "pitch": i16(7) / 100,
                                    "neck_pan": i16(9) / 100, "neck_tilt": i16(11) / 100, "max_temp": p[13], "max_temp_id": p[14]})
            elif typ == MSG["EVENT"]:
                self.events.append({"t": t, "code": p[0], "name": EVENT.get(p[0], str(p[0])), "arg": p[1] | (p[2] << 8)})
            elif typ == MSG["INFO"]:
                self.info = {"proto": p[0], "fw": (p[1], p[2]), "joints": p[3], "gesture_hash": p[4] | (p[5] << 8)}

    def event_names(self):
        return [e["name"] for e in self.events]


class Sil:
    cycle_tap = None                                         # 펌웨어 주기마다 cycle_tap(sil) — 영상 찍을 때만 건다

    def __init__(self, sim=None, pose=None, rand=None, volts=None, servo_set=None, xml_path=None, backlash_deg=0.0, compute_us=1500.0, imu=None, configured=True, hand=True):
        """sim을 주지 않으면 1호기 R3의 보행 시뮬(WalkSim — 판정 모델, 서보 값 묶음 servo_set)을 만들고 pose(기본 서기 자세, deg)로 세운다."""
        from sim import walk
        from sim.walk import w2
        from sim.walk.estimator import imu_pos
        self.core = Core()
        J = self.core.joints
        if sim is None:
            from sim.stage3 import scenarios as sc
            from sim.stage3.gate31 import resolve
            from sim.walk.servo import WalkSim
            P = walk.robot_params()
            opt = resolve(P, walk.cfg()["robot"]["option"])
            sim = WalkSim(opt["variant"], P, rand, volts=volts, kinds=opt["kinds"], xml_path=xml_path or w2.judge_xml(w2.base_name()),
                          servo_set=servo_set or walk.cfg()["servo_model"]["default_set"], backlash_deg=backlash_deg)
            mujoco.mj_setConst(sim.m, sim.d)
            sim.set_pose(pose or sc.stand_pose(P))
        self.sim = sim
        self.plant = SimPlant(sim, J, imu_pos(), gen.imu_mount(), hand=hand, **(imu or {}))
        self.bus = SimBus(gen.servo_table(), gen.SERVO_COMMON, plant=self.plant, configured=configured)
        self.bus.compute_us = float(compute_us)
        self.board = Board(self.bus)
        self.board.imu = self.plant.imu
        self.core.attach(self.board)
        self.core.L.fw_robot_new()
        self.phone = Phone(self.board)
        self.t = 0.0
        self.log = []                                         # run(record=...)이 주기마다 적은 것

    def state(self) -> dict:
        u, f = (C.c_uint32 * 32)(), (C.c_float * 48)()
        self.core.L.fw_robot_state(u, f)
        f = np.array(f[:])
        return {"act": ACT[u[0]], "pose": int(u[1]), "want": int(u[2]), "mode": int(u[3]), "flags": int(u[4]), "cycle": int(u[5]), "overruns": int(u[6]),
                "mon_blocked": int(u[7]), "mon_checks": int(u[8]), "mon_pair": int(u[9]) - 2, "reflex": bool(u[10]), "fall_dir": ("front", "back", "side")[u[11]],
                "present": int(u[12]), "config_bad": int(u[13]), "fault": int(u[14]), "torque_on": int(u[15]), "link_ok": bool(u[16]), "powering_off": bool(u[17]),
                "bus": {"tx": int(u[18]), "rx": int(u[19]), "timeout": int(u[20]), "crc": int(u[21])}, "link": {"rx": int(u[22]), "bad": int(u[23]), "old": int(u[24])}, "neck_relaxed": bool(u[25]), "tilted_slow": bool(u[26]),
                "gesture": int(u[27]), "gesture_key": int(u[28]), "gesture_aborting": bool(u[29]), "gesture_side": int(u[30]), "gesture_lean": float(f[44]),
                "target": f[0:20].copy(), "cap": f[20:24].copy(), "v": f[24:26].copy(), "cx_b": float(f[26]), "roll": float(f[27]), "pitch": float(f[28]),
                "cos_tilt": float(f[29]), "g": f[30:33].copy(), "phase": float(f[33]), "cmd": f[34:37].copy(), "battery_v": float(f[37]), "w_left": float(f[38]), "gyro": f[39:42].copy(), "fmag": float(f[42]), "rate_peak": float(f[43])}

    def run(self, seconds: float, on_cycle=None, until=None):
        """seconds 동안 굴린다. on_cycle(self)는 펌웨어 주기마다, until(self) → True면 멈춘다. → 실제로 굴린 시간."""
        L = self.core.L
        t_end = self.bus.t + seconds
        t_start = self.bus.t
        while self.bus.t < t_end:
            self.phone.tick(self.bus.t)
            if L.fw_robot_loop():
                if self.plant.hand_on:                        # 펌웨어가 일어서서 버티기 시작하면(서기·앉기 자세) 0.5초 뒤 손을 놓는다
                    u = (C.c_uint32 * 32)()
                    f = (C.c_float * 48)()
                    L.fw_robot_state(u, f)
                    if ACT[u[0]] == "HOLD":
                        self._hold_t = getattr(self, "_hold_t", self.bus.t)
                        if self.bus.t - self._hold_t >= 0.5:
                            self.plant.release_hand()
                if Sil.cycle_tap is not None:                 # 영상용: 펌웨어 주기마다 상태가 바뀌는 때를 적는다
                    Sil.cycle_tap(self)
                if on_cycle is not None:
                    on_cycle(self)
                if until is not None and until(self):
                    break
            else:
                wait = (int(L.fw_robot_next_us()) - (int(self.bus.t * 1e6) & 0xFFFFFFFF)) & 0xFFFFFFFF
                if wait > 0x7FFFFFFF:
                    wait = 0
                self.board.tick(max(wait, 1.0))
        self.phone.tick(self.bus.t)
        return self.bus.t - t_start

    def base_xy(self):
        return self.sim.d.qpos[0:2].copy()
