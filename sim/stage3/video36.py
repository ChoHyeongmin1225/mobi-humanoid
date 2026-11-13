"""단계 3.6 뒤 시뮬 영상(사용자 지시 2026-11-11 밤): 1호기 설정 이름값 동작을 CAD 메시 실제 색으로, 두 카메라 나란히.

    python -m sim.stage3.video36 all            # 약 15분 → out/videos/*.mp4(커밋 안 함), docs/reports/stage36_videos/*.png(장면 6장),
                                                #   out/reports/stage36_videos.json(영상 목록·관찰 지표)
    python -m sim.stage3.video36 one fwd_10     # 하나만

설정: 1호기 R3(고관절 롤 XM430 + 무릎 XC430 + XL430 16), 덮개 없음(외장 자리값 0), 10.2 V, 서기 무릎 20°, 앞뒤 추정 켬(목표 0 mm),
옆 쏠림 적분 켬, XM430 전류 제한, 회전·한 발 서기 중 추정 유지(모두 params 그대로). 폰은 1호기 어림(phone.render_outline 167 × 82 × 13,
질량은 params phone.mass_max 280 g — 1호기 실측 전) — 물리 모델도 그 외곽(sim.stage3.model.build(phone='case'))이고 제어기도 같은 모델.
무작위 64벌 영상(⑫)은 게이트(가장 큰 폰 모델)의 그 벌을 1호기 어림 폰 모델로 다시 돌린 것이다(결과가 다르면 목록에 적는다).
화면: 부품 CAD 메시(출력물 짙은 회색, 서보 검정, 혼 은색), 밝은 격자 바닥, 몸통을 따라가는 3/4 앞(로봇 오른쪽 앞 45°, 위 15°)과
왼쪽 옆 카메라를 나란히 1920 × 1080, 30 fps, 실제 속도, H.264(ffmpeg -preset veryfast -crf 23, imageio-ffmpeg 안의 ffmpeg).
왼쪽 위 글자: 동작 이름, 명령, 경과 시간, 그 순간(앞 1/30초) 순간 토크 ÷ 순간 한도가 가장 큰 관절과 비, 자기 충돌 감시가 막은 명령 수(누적),
넘어지면 '넘어짐'. 관찰 지표(영상마다): 발 미끄러짐(디딘 발 — 무게 20% 넘게 실린 발바닥의 수평 속도), 끌림(무게 5% 아래로 가볍게
닿은 채 수평으로 움직인 발), 손(아래팔)–다리 가장 가까운 거리, 머리 흔들림(머리 각속도에서 몸통 각속도를 뺀 RMS).
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load

VID = ROOT / "out" / "videos"
MESH = VID / "meshes"
SHEETS = ROOT / "docs" / "reports" / "stage36_videos"
OUT = ROOT / "out" / "reports" / "stage36_videos.json"
SIM_DIR = ROOT / "out" / "sim"
FPS = 30
W, H = 1920, 1080
CAM = {"iso": {"azimuth": 135.0, "elevation": -15.0, "label": "3/4 앞(오른쪽 앞 45°, 위 15°)"},
       "side": {"azimuth": -90.0, "elevation": -4.0, "label": "왼쪽 옆"}}
CAM_DIST = 0.8                # m(세로 화각 45°: 보는 높이 둘레 ±0.33 m)
LOOK_Z = 0.28                 # m(카메라가 보는 높이 — 로봇을 화면 아래쪽에 두어 위쪽 글자와 겹치지 않게, 위아래로 따라가지 않음)
LOOK_TAU = 0.4                # s(카메라가 몸통을 따라가는 거르기 시간)
REAL = {"print": (0.26, 0.265, 0.28, 1.0), "servo": (0.07, 0.07, 0.08, 1.0), "horn": (0.62, 0.63, 0.66, 1.0),
        "phone": (0.05, 0.05, 0.06, 1.0), "screen": (0.10, 0.11, 0.14, 1.0), "pad": (0.12, 0.12, 0.12, 1.0),
        "magnet": (0.55, 0.56, 0.60, 1.0)}
HIDDEN = ("keepout", "battery", "pcb")
OPTION = "R3"
AFTER_FALL_S = 1.5
SHEET_N = 6
SHEET_W = 1920


# ================================================================ 모델
def physics_xml(P) -> Path:
    """1호기 어림 폰 외곽의 단계 3 R3 모델(질량은 params)."""
    from sim.stage3 import model as md
    SIM_DIR.mkdir(parents=True, exist_ok=True)
    path = SIM_DIR / "robot_stage3_xmc_case.xml"
    xml, _ = md.build(P, "xmc", phone="case")
    path.write_text(xml, encoding="utf-8")
    return path


def fall_xml_case(P, src: Path) -> Path:
    path = SIM_DIR / "stage36_fall_xmc_case.xml"
    txt = src.read_text(encoding="utf-8").replace('contype="0" conaffinity="0" group="1"', 'contype="0" conaffinity="1" group="1"')
    path.write_text(txt, encoding="utf-8")
    return path


def _color(p):
    if p.printed:
        return REAL["print"]
    return REAL.get(p.kind, REAL["pad"])


def visual_xml(P, src: Path) -> str:
    """물리 모델 + 부품 CAD 메시(링크 좌표, 실제 색, 충돌 없음) + 밝은 격자 바닥·하늘·그림자 조명. 그리기만(물리 단계 안 함)."""
    from cad import render, scene
    from cad.assemblies import robot as rb
    A = rb.assembly(P)
    parts = [p for p in scene.scene_parts(P, A, [q for q in A["parts"] if q.kind not in HIDDEN], "case")]
    MESH.mkdir(parents=True, exist_ok=True)
    links = A["links"]
    assets, by_link = [], {}
    for i, p in enumerate(parts):
        if p.solid is None:
            continue
        V, F = render.tessellate(p.solid, 0.05, 0.25)
        if not len(V) or not len(F):
            continue
        o = np.asarray(links[p.link].origin, float)
        f = MESH / f"m{i:03d}_{p.name}.stl"
        render.write_stl(f, V - o, F)
        rgba = " ".join(f"{c:.3f}" for c in _color(p))
        assets.append(f'    <mesh name="vm{i}" file="{f}" scale="0.001 0.001 0.001" inertia="shell"/>')
        assets.append(f'    <material name="vc{i}" rgba="{rgba}" specular="0.25" shininess="0.35" reflectance="0"/>')
        by_link.setdefault(p.link, []).append(f'<geom name="vis_{p.name}" type="mesh" mesh="vm{i}" material="vc{i}" '
                                              f'contype="0" conaffinity="0" group="0" mass="0"/>')
    txt = src.read_text(encoding="utf-8")
    txt = txt.replace('inertiafromgeom="true"', 'inertiafromgeom="false"')
    txt = txt.replace('<visual><global offwidth="1600" offheight="1600"/></visual>',
                      f'<visual><global offwidth="{W}" offheight="{H}"/><quality shadowsize="4096"/>'
                      '<headlight ambient="0.38 0.38 0.38" diffuse="0.35 0.35 0.35" specular="0.05 0.05 0.05"/></visual>')
    asset = ("  <asset>\n"
             '    <texture name="grid" type="2d" builtin="flat" width="512" height="512" rgb1="0.97 0.97 0.975" mark="edge" markrgb="0.72 0.74 0.78"/>\n'
             '    <material name="grid" texture="grid" texrepeat="10 10" texuniform="true" reflectance="0"/>\n'
             '    <texture name="sky" type="skybox" builtin="gradient" width="256" height="256" rgb1="1 1 1" rgb2="0.88 0.90 0.93"/>\n'
             + "\n".join(assets) + "\n  </asset>\n")
    txt = txt.replace("  <worldbody>", asset + "  <worldbody>", 1)
    txt = txt.replace('<geom name="floor" type="plane" size="5 5 0.1" friction="1 0.02 0.002" contype="1" conaffinity="1" rgba="0.85 0.85 0.85 1"/>',
                      '<geom name="floor" type="plane" size="20 20 0.1" material="grid" contype="1" conaffinity="1"/>')
    txt = txt.replace('<light directional="true" pos="0 0 2" dir="-0.3 0.3 -1"/>',
                      '<light directional="true" pos="0 0 3" dir="-0.35 0.25 -1" diffuse="0.55 0.55 0.55" specular="0.15 0.15 0.15" castshadow="true"/>')
    lines = txt.split("\n")
    out = []
    for ln in lines:
        out.append(ln)
        s = ln.strip()
        if s.startswith("<body name="):
            name = s.split('"')[1]
            ind = ln[:len(ln) - len(ln.lstrip())] + "  "
            for g in by_link.get(name, []):
                out.append(ind + g)
    return "\n".join(out)


# ================================================================ 기록
class Recorder:
    """물리 단계마다 불린다(sim.on_step). 기록 중(step_policy(record=True))일 때 1/FPS마다 qpos와 지표를 남긴다."""

    def __init__(self, sim, P, prev=None, t_offset=0.0):
        m = sim.m
        self.sim, self.P, self.prev = sim, P, prev
        self.frames = []
        self.next_t = None
        self.peak = np.zeros(len(sim.joints))
        self.lim = np.array([s["peak_lim"] for s in sim.sp])
        from sim.stage3.model import sole_ids
        self.sole = {s: m.geom(f"{s}_foot__sole").id for s in ("l", "r")}
        self.sole_all = {s: sole_ids(m, s) for s in ("l", "r")}            # v0.14 뒤꿈치 홈 바깥 띠까지
        self.floor = m.geom("floor").id
        self.mg = float(m.body_subtreemass[1]) * 9.81
        self.head = m.body("head").id
        self.base = m.body("base_link").id
        hand = {s: [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == f"{s}_forearm" and m.geom_contype[g] == 0
                    and "__" in m.geom(g).name and not m.geom(g).name.endswith(("fasteners", "cover0", "cover1"))] for s in ("l", "r")}
        leg = {s: [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in (f"{s}_hip_roll_link", f"{s}_thigh", f"{s}_shin")
                   and not m.geom(g).name.endswith("fasteners")] for s in ("l", "r")}
        self.hand_leg = [(a, b) for s in ("l", "r") for a in hand[s] for b in leg[s]]
        self.ft = np.zeros(6)
        self.vel = np.zeros(6)
        self.slip_max = 0.0
        self.scuff_s = 0.0
        self.hand_leg_min = math.inf
        self.head_w = []
        self.rec = False
        self.blocked = 0
        self.t_offset = t_offset

    def __call__(self, sim):
        if self.prev is not None:
            self.prev(sim)
        if not self.rec:
            return
        m, d = sim.m, sim.d
        self.peak = np.maximum(self.peak, np.abs(d.ctrl) / self.lim)
        if self.next_t is None:
            self.next_t = float(d.time)
        if d.time + 1e-9 < self.next_t:
            return
        self.next_t += 1.0 / FPS
        loads = {s: 0.0 for s in self.sole}
        for i in range(d.ncon):
            c = d.contact[i]
            for s, gs in self.sole_all.items():
                if (c.geom1 in gs or c.geom2 in gs) and self.floor in (c.geom1, c.geom2):
                    mujoco.mj_contactForce(m, d, i, self.ft)
                    loads[s] += self.ft[0]
        for s, g in self.sole.items():
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, g, self.vel, 0)
            vh = float(np.hypot(self.vel[3], self.vel[4]))
            if loads[s] > 0.2 * self.mg:
                self.slip_max = max(self.slip_max, vh)
            elif 0.0 < loads[s] < 0.05 * self.mg and vh > 0.05:
                self.scuff_s += 1.0 / FPS
        dmin = min((mujoco.mj_geomDistance(m, d, a, b, 0.05, self.ft) for a, b in self.hand_leg), default=math.inf) * 1000
        self.hand_leg_min = min(self.hand_leg_min, dmin)
        wh = d.cvel[self.head][:3] - d.cvel[self.base][:3]
        self.head_w.append(float(np.linalg.norm(wh)))
        j = int(np.argmax(self.peak))
        self.frames.append({"t": float(d.time) - self.t_offset, "qpos": d.qpos.copy(), "joint": sim.joints[j],
                            "ratio": float(self.peak[j]), "blocked": int(self.blocked), "fallen": bool(sim.fallen()),
                            "base": d.xpos[self.base].copy(), "hand_leg": dmin})
        self.peak[:] = 0.0

    def summary(self):
        hw = np.degrees(np.array(self.head_w)) if self.head_w else np.zeros(1)
        return {"foot_slip_max_mps": round(self.slip_max, 3), "light_contact_moving_s": round(self.scuff_s, 2),
                "hand_leg_min_mm": None if not math.isfinite(self.hand_leg_min) else round(self.hand_leg_min, 1),
                "head_rel_rate_rms_dps": round(float(np.sqrt(np.mean(hw ** 2))), 1), "head_rel_rate_p99_dps": round(float(np.percentile(hw, 99)), 1)}


def _video_sim_class(P, base=None):
    """기록(Recorder)·감시 막음 세기를 붙인 Sim. base = 다른 Sim 하위 클래스(폰 프로브 등)."""
    from sim.collision.monitor import FastMonitor
    from sim.stage3 import servo as sv
    parent = base or sv.Sim
    mon = FastMonitor()

    class VideoSim(parent):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.recorder = Recorder(self, P, self.on_step)
            self.on_step = self.recorder

        def step_policy(self, record=True):
            self.recorder.rec = bool(record)
            return super().step_policy(record)

        def command(self, angles_deg):
            if self.recorder.rec and not self.fallen():     # 넘어진 뒤(안전 동작 중)는 세지 않는다
                rg = mon.ranges
                full = {j: math.degrees(v) for j, v in zip(self.joints, self.target)}
                full.update(angles_deg)
                cl = {j: min(max(v, rg[j][0]), rg[j][1]) if j in rg else v for j, v in full.items()}
                if mon.check_fast(cl):
                    self.recorder.blocked += 1
            return super().command(angles_deg)
    return VideoSim


# ================================================================ 장면
def _kw(P):
    from sim.stage3 import gate31 as g31
    opt = g31.resolve(P, OPTION)
    return {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"]}


def _walk_seg(P, scen, seconds, side_mm=None, rand=None, arm_fn=None):
    from sim.stage3 import gate31 as g31
    from sim.stage3 import gate32 as g32
    from sim.stage3 import gate33 as g33
    from sim.stage3 import scenarios as sc
    from sim.stage3.gate import _Override
    g33._use_best33()
    gp = g32.gaits_for(P, OPTION)[0][scen]["gp"]
    cls = _video_sim_class(P)
    orig = sc.Sim
    sc.Sim = cls
    try:
        if side_mm is not None:
            with _Override(P.stage3.walks31[scen], {"side_mm": float(side_mm)}):
                r, tr = g31.walk31(P, OPTION, scen, gp, rand=rand, volts=float(P.actuation.judge_voltage), seconds=seconds,
                                   monitor_every=0, dist_every=0, arm_fn=arm_fn, keep_trace=True)
        else:
            r, tr = g31.walk31(P, OPTION, scen, gp, rand=rand, volts=float(P.actuation.judge_voltage), seconds=seconds,
                               monitor_every=0, dist_every=0, arm_fn=arm_fn, keep_trace=True)
    finally:
        sc.Sim = orig
    cfg = r.get("cfg") or g31.gait_cfg(P, scen, gp)
    sim = tr[0] if tr else None
    return sim, bool(r.get("ok")), cfg


def _static_seg(P, fn, *a, **k):
    from sim.stage3 import scenarios as sc
    cls = _video_sim_class(P)
    orig = sc.Sim
    sc.Sim = cls
    try:
        out = fn(*a, **k)
    finally:
        sc.Sim = orig
    sim, ok = out[0], out[1]
    return sim, bool(ok)


def _arms_up(P, seconds=10.0):
    """만세(stage21_poses arms_up_v): 2초에 올리고 4초 들고 2초에 내린다."""
    from sim.stage3 import scenarios as sc
    cls = _video_sim_class(P)
    sim = cls("xmc", P, None, **_kw(P))
    sim.set_pose(sc.stand_pose(P))
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    st = sc.stand_pose(P)
    up = dict(st, **dict(P.stage21_poses.arms_up_v))
    hz = P.stage3.policy_hz
    ok = True
    for k in range(int(seconds * hz)):
        t = k / hz
        a = sc._cos(t / 2.0) if t < 6.0 else 1.0 - sc._cos((t - 6.0) / 2.0)
        tg = sc._blend(st, up, a)
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(True)
        if sim.fallen():
            ok = False
            break
    return sim, ok


def _head_seq(P):
    """좌우 보기 → 끄덕임 → 고개 젖히기(look_up_turn)를 이어서(params head36 motions·neck.gaze)."""
    from sim.stage3 import head36 as h36
    from sim.stage3 import scenarios as sc
    cls = _video_sim_class(P)
    sim = cls("xmc", P, None, **_kw(P))
    sim.set_pose(sc.stand_pose(P))
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    st = sc.stand_pose(P)
    hz = P.stage3.policy_hz
    pr = P.neck.gaze
    prof = h36.Profile(pr.v_max_dps, pr.a_max_dps2, 1.0 / hz, {"neck_pan": 0.0, "neck_tilt": 0.0})
    marks, t0, ok = [], 0.0, True
    for name in ("look_lr", "nod", "look_up_turn"):
        mo = P.stage3.head36.motions[name]
        marks.append((t0, name))
        for k in range(int(round(float(mo.seconds) * hz))):
            tg = dict(st)
            tg.update(prof(h36.head_target(mo, k / hz)))
            w.feedback(tg)
            sim.command(tg)
            sim.step_policy(True)
            if sim.fallen():
                ok = False
                break
        t0 += float(mo.seconds)
    return sim, ok, marks


def _shutdown(P):
    """끄기(SPEC 6장): 앉은 자세(고관절 굽힘 40°, 무릎 75°, 발목 −35°, 몸통 똑바로, 팔을 내림)로 3초에 간 뒤 1초 버티고 토크를 끈다(4초 지켜봄).
    고관절 45°·무릎 90°면 발바닥을 붙이는 발목이 −45°로 범위(−43°) 밖이고, 발목 −40°도 균형 보정이 더해지면 감시(발–정강이, −41°부터)가
    명령을 막았다(영상 첫 판에서 77번) — 발목 −35°는 보정 −4°까지 막히지 않는다."""
    from sim.stage3 import scenarios as sc
    cls = _video_sim_class(P)
    sim = cls("xmc", P, None, **_kw(P))
    sim.set_pose(sc.stand_pose(P))
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    st = sc.stand_pose(P)
    sit = dict(st)
    for s in ("l", "r"):
        sit.update({f"{s}_hip_pitch": -40.0, f"{s}_knee": 75.0, f"{s}_ankle_pitch": -35.0, f"{s}_shoulder_roll": 0.0})
    hz = P.stage3.policy_hz
    ok = True
    for k in range(int(5.0 * hz)):
        a = sc._cos((k + 1) / (3.0 * hz))
        tg = sc._blend(st, sit, a)
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(True)
    t_off = float(sim.d.time)
    sim.pwm_frac[:] = 0.0                                  # 토크 끔(관절 마찰만)
    for k in range(int(4.0 * hz)):
        sim.command(sit)
        sim.step_policy(True)
    return sim, ok, t_off


def _fall_seg(P, case, reflex_map, fall_xml):
    from sim.stage3 import head36 as h36
    cls = _video_sim_class(P)
    r, sim = h36.fall_run(P, case, True, sim_cls=cls, xml=str(fall_xml), record=True, reflex_map=reflex_map)
    return sim, r


def _continue_after_fall(sim, seconds=AFTER_FALL_S):
    """넘어진 뒤 마지막 목표 그대로 seconds 더 돌려 넘어지는 모습을 남긴다."""
    hz = sim.P.stage3.policy_hz
    tg = {j: math.degrees(v) for j, v in zip(sim.joints, sim.target)}
    for _ in range(int(seconds * hz)):
        sim.command(tg)
        sim.step_policy(True)


def scenes(P):
    """영상 목록: 이름 → (제목, 만들기)."""
    T = P.stage3.single_leg31
    phases = [(T.shift, "shift"), (T.lift, "lift"), (T.hold, "hold"), (T.lower, "lower"), (T.back, "back"), (T.stand, "stand")]
    slow = [(2 * d, n) for d, n in phases]
    return {
        "stand": "① 서기 10초",
        "fwd_10": "② 앞 걸음 0.10 m/s(게이트)",
        "fwd_15": "③ 앞 걸음 0.15 m/s(목표, 참고)",
        "side_40_l": "④ 옆걸음 40 mm 왼쪽",
        "side_40_r": "④ 옆걸음 40 mm 오른쪽",
        "turn_12": "⑤ 제자리 회전(걸음마다 12°)",
        "single_l": "⑥ 한 발 서기 — 왼발로 서기(오른발 듦)",
        "single_r": "⑥ 한 발 서기 — 오른발로 서기(왼발 듦)",
        "single_r_slow": "⑥ 한 발 서기 0.5배 속도 — 오른발로 서기",
        "squat": "⑦ 쪼그려 앉기와 일어서기",
        "wave": "⑧ 손 흔들기",
        "point": "⑧ 가리키기",
        "hug": "⑧ 안기(hug_90)",
        "arms_up": "⑧ 만세(arms_up_v)",
        "head": "⑨ 머리 동작: 좌우 보기 → 끄덕임 → 고개 젖히기",
        "shutdown": "⑩ 끄기: 앉은 자세 → 토크 끔",
        "fall_front": "⑪ 넘어짐과 머리 반사 — 앞(SPEC 반사 ↔ 제안 반사)",
        "fall_back_side": "⑪ 넘어짐과 머리 반사 — 뒤·옆",
        "random_worst": "⑫ 앞 걸음 0.10 무작위 64벌 — 버틴 것 중 가장 나쁜 벌",
        "random_fell": "⑫ 앞 걸음 0.10 무작위 64벌 — 넘어진 벌",
    }, phases, slow


def _random_pick(P):
    """게이트(stage36_gate.json) R3 fwd_10 무작위에서 버틴 것 중 최악 벌(worst 최대)·넘어진 벌(첫 번째)."""
    g = json.loads((ROOT / "out" / "reports" / "stage36_gate.json").read_text(encoding="utf-8"))
    rows = g["options"][OPTION]["random"]["fwd_10"]
    ok = [(i, r) for i, r in enumerate(rows) if r.get("ok")]
    worst = max(ok, key=lambda ir: ir[1].get("worst") or 0.0) if ok else None
    fell = next(((i, r) for i, r in enumerate(rows) if not r.get("ok")), None)
    return worst, fell


PHYS = SIM_DIR / "robot_stage3_xmc_case.xml"
VIS = SIM_DIR / "visual_xmc_case.xml"


def prepare(P):
    """물리 모델(1호기 어림 폰)·그림 모델(메시)을 한 번 만든다(일꾼들이 같이 읽음)."""
    phys = physics_xml(P)
    VIS.write_text(visual_xml(P, phys), encoding="utf-8")
    fall_xml_case(P, phys)
    return phys


def make(name, P=None):
    """한 장면을 시뮬하고 (프레임, 정보)를 돌려준다. prepare()가 먼저 돈 뒤."""
    from sim.stage3 import servo as sv
    P = P or load()
    phys = PHYS
    # 영상은 바닥 접촉 모델(부품 상자 모두 바닥과 닿음 — 발바닥만 닿는 게이트 모델과는 다른 부품이 바닥에 닿기 전까지 같다).
    # 게이트 모델이면 넘어지거나 토크를 끈 뒤 몸이 바닥을 뚫고 내려간다
    sv.MODEL_OVERRIDE["xmc"] = str(SIM_DIR / "stage36_fall_xmc_case.xml")
    titles, phases, slow = scenes(P)
    info = {"name": name, "title": titles[name], "phone": list(P.phone.render_outline), "phone_mass_g": float(P.phone.mass_max)}
    segs = []
    from sim.stage3 import scenarios as sc
    kw = _kw(P)
    if name == "stand":
        sim, ok = _static_seg(P, sc.stand, P, "xmc", seconds=10.0, sim_kw=kw)
        info["command"] = f"서기(무릎 {P.stance.stand_knee_deg:g}°), 앞뒤 추정 켬"
        segs.append((sim, ok, None))
    elif name in ("fwd_10", "fwd_15", "turn_12"):
        sim, ok, cfg = _walk_seg(P, name, 15.0)
        step = cfg["vx"] * cfg["step_s"] * 1000
        info["command"] = (f"vx {cfg['vx']:.2f} m/s, 한 걸음 {step:.0f} mm, 걸음 {cfg['step_s']:.2f} s, 무릎 {cfg['knee']:g}°" if name != "turn_12"
                           else f"걸음마다 {cfg['wz']:g}°, 걸음 {cfg['step_s']:.2f} s, 무릎 {cfg['knee']:g}°")
        segs.append((sim, ok, None))
    elif name.startswith("side_40"):
        mm = 40.0 if name.endswith("_l") else -40.0
        sim, ok, cfg = _walk_seg(P, "side_40", 10.0, side_mm=mm)
        info["command"] = f"옆 {'왼쪽' if mm > 0 else '오른쪽'} 한 걸음 {abs(mm):.0f} mm, 걸음 {cfg['step_s']:.2f} s, 무릎 {cfg['knee']:g}°"
        segs.append((sim, ok, None))
    elif name.startswith("single"):
        stance = "l" if name == "single_l" else "r"
        ph = slow if name.endswith("slow") else phases
        sim, ok = _static_seg(P, sc.single_leg, P, "xmc", stance, rand=None, lean_min=0.0, phases=ph, sim_kw=kw)
        info["command"] = "무게 옮기기 → 한 발 들기 → 3초 유지 → 내리기 → 돌아오기" + (" (0.5배 속도)" if name.endswith("slow") else "")
        segs.append((sim, ok, None))
    elif name == "squat":
        sim, ok = _static_seg(P, sc.squat, P, "xmc", sim_kw=kw)
        sq, ps = P.stage3.squat, P.poses.squat
        info["command"] = f"무릎 {ps.knee:g}°·발목 {ps.ankle_pitch:g}°(고관절은 균형)까지 {sq.down_s:g}초, {sq.hold_s:g}초 버팀, 일어서기"
        segs.append((sim, ok, None))
    elif name in ("wave", "point", "hug"):
        sim, ok = _static_seg(P, sc.arms, P, "xmc", name, seconds=10.0, sim_kw=kw)
        info["command"] = {"wave": "오른팔 어깨 롤 160°·팔꿈치 60° ± 30° 1 Hz", "point": "오른팔 앞으로 90°", "hug": "두 팔 앞 90° + 팔꿈치 안쪽 90°"}[name]
        segs.append((sim, ok, None))
    elif name == "arms_up":
        sim, ok = _arms_up(P)
        info["command"] = "두 팔 위 180°, 어깨 롤 바깥 5°(2초 올림·4초·2초 내림)"
        segs.append((sim, ok, None))
    elif name == "head":
        sim, ok, marks = _head_seq(P)
        pr = P.neck.gaze
        info["command"] = f"계단 목표를 {pr.v_max_dps:g}°/s·{pr.a_max_dps2:g}°/s²로 따라감"
        info["marks"] = marks
        segs.append((sim, ok, None))
    elif name == "shutdown":
        sim, ok, t_off = _shutdown(P)
        info["command"] = "앉은 자세(고관절 40°·무릎 75°·발목 −35°·팔 내림)로 3초 → 1초 → 토크 끔"
        info["torque_off_t"] = round(t_off, 2)
        segs.append((sim, ok, None))
    elif name in ("fall_front", "fall_back_side"):
        from sim.stage3 import head36 as h36
        fx = SIM_DIR / "stage36_fall_xmc_case.xml"
        cases = h36.fall_cases(P)
        front = next(c for c in cases if c["dir"] == "front" and c["i"] == 1)
        back = next(c for c in cases if c["dir"] == "back" and c["i"] == 0)
        rows = []
        side = next(c for c in cases if c["dir"] == "right" and c["i"] == 1)
        plan = (((front, "v19", "앞 — SPEC 반사(들기 −50°)"), (front, h36.AWAY_UP, "앞 — 제안 반사(고개 옆 ±90° + 들기)"))
                if name == "fall_front" else
                ((back, "v19", "뒤 — SPEC 반사(숙임 +20°)"), (side, "v19", "옆 — SPEC 반사(팬 가운데)"),
                 (side, h36.AWAY_UP, "옆 — 제안 반사(위로 가는 옆 ±90°)")))
        for case, rmap, lab in plan:
            sim, r = _fall_seg(P, case, rmap, fx)
            rows.append({"label": lab, "phone_hits": r["phone_hits"][:3], "screen_first": r["screen_first"]})
            segs.append((sim, True, lab + (" → 화면이 먼저 닿음" if r["screen_first"] else " → 화면 안 닿음" if not any(
                f_ == "screen" for _, f_ in r["phone_hits"]) else " → 화면이 나중에 닿음")))
        info["command"] = "몸통을 밀어 넘어뜨림 → 기울기 50°에서 몸 Goal PWM 100, 목 반사"
        info["falls"] = rows
    elif name.startswith("random"):
        from sim.stage3.gate import random_cases
        worst, fell = _random_pick(P)
        pick = worst if name == "random_worst" else fell
        if pick is None:
            return None, dict(info, skipped="넘어진 벌 없음")
        i, row = pick
        c = random_cases(P, len(json.loads((ROOT / "out" / "reports" / "stage36_gate.json").read_text(encoding="utf-8"))
                                ["options"][OPTION]["random"]["fwd_10"]), P.stage3.random.seed)[i]
        rr = dict(c)
        rr["com_mm"] = np.array(c["com_mm"])
        out_roll = P.arm.walk_shoulder_roll_out
        from sim.stage3 import gate32 as g32
        from sim.stage3 import gate33 as g33
        g33._use_best33()
        T = g32.gaits_for(P, OPTION)[0]["fwd_10"]["gp"]["step_s"]

        def arm_fn(t, r=rr):
            a = r["arm_amp_deg"] * math.sin(math.pi / T * t + r["arm_phase"])
            return {"l_shoulder_pitch": a, "r_shoulder_pitch": -a, "l_shoulder_roll": out_roll, "r_shoulder_roll": -out_roll}
        sim, ok, cfg = _walk_seg(P, "fwd_10", 15.0, rand=rr, arm_fn=arm_fn)
        info["command"] = f"vx {cfg['vx']:.2f} m/s, 무작위 {i}번 벌(무게중심 {c['com_mm'][0]:+.1f}/{c['com_mm'][1]:+.1f} mm 등)"
        info["random_index"] = i
        info["gate_row"] = {"ok": row.get("ok"), "worst": row.get("worst")}
        info["video_ok"] = ok
        segs.append((sim, ok, None))
    frames, metrics, t0 = [], [], 0.0
    for sim, ok, lab in segs:
        if (not ok or sim.fallen()) and not name.startswith("fall_"):   # 넘어짐 장면은 판정 뒤 after_s를 이미 담는다
            _continue_after_fall(sim)
        fr = sim.recorder.frames
        if not fr:
            continue
        base_t = fr[0]["t"]
        for f in fr:
            f = dict(f, t=f["t"] - base_t + t0, seg=lab)
            frames.append(f)
        t0 = frames[-1]["t"] + 1.0 / FPS
        metrics.append(sim.recorder.summary())
    info["ok"] = all(ok for _, ok, _ in segs)
    info["fallen"] = any(f["fallen"] for f in frames)
    info["duration_s"] = round(len(frames) / FPS, 2)
    j = max(frames, key=lambda f: f["ratio"]) if frames else None
    info["max_ratio"] = {"joint": j["joint"], "ratio": round(j["ratio"], 3), "t": round(j["t"], 2)} if j else None
    info["monitor_blocked"] = max((f["blocked"] for f in frames), default=0)
    info["metrics"] = metrics
    return frames, info


# ================================================================ 그리기·영상
def _font(size):
    from cad import scene
    return scene.font(size)


def render_video(frames, info, vis_xml: str, path: Path):
    import imageio_ffmpeg
    from PIL import Image, ImageDraw
    m = mujoco.MjModel.from_xml_string(vis_xml)
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, height=H, width=W // 2)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1
    cams = {}
    for k, c in CAM.items():
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth, cam.elevation, cam.distance = c["azimuth"], c["elevation"], CAM_DIST
        cams[k] = cam
    exe = imageio_ffmpeg.get_ffmpeg_exe()
    path.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen([exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
                             "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", str(path)],
                            stdin=subprocess.PIPE)
    f_big, f_mid, f_small = _font(34), _font(25), _font(22)
    look = None
    sheet_idx = set(int(round((k + 0.5) * len(frames) / SHEET_N)) for k in range(SHEET_N))
    shots = []
    a = 1.0 - math.exp(-1.0 / FPS / LOOK_TAU)
    for n, f in enumerate(frames):
        d.qpos[:] = f["qpos"]
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        b = f["base"]
        look = np.array([b[0], b[1]]) if look is None else look + a * (np.array([b[0], b[1]]) - look)
        panes = []
        for k, cam in cams.items():
            cam.lookat[:] = [look[0], look[1], LOOK_Z]
            r.update_scene(d, camera=cam, scene_option=opt)
            panes.append(r.render())
        img = Image.fromarray(np.hstack(panes))
        dr = ImageDraw.Draw(img, "RGBA")
        lines = [(info["title"], f_big, (15, 15, 15)), (f"명령: {info.get('command', '')}", f_mid, (30, 30, 30))]
        seg = f.get("seg")
        if seg:
            lines.append((seg, f_mid, (30, 30, 30)))
        if info.get("marks"):
            cur = [nm for t0, nm in info["marks"] if f["t"] >= t0]
            if cur:
                lines.append((f"지금: {cur[-1]}", f_mid, (30, 30, 30)))
        lines += [(f"시간 {f['t']:5.2f} s · 자기 충돌 감시가 막은 명령 {f['blocked']}", f_mid, (30, 30, 30)),
                  (f"부담이 가장 큰 관절: {f['joint']} {f['ratio']:.2f}(순간 ÷ 순간 한도)", f_mid, (160, 30, 20) if f["ratio"] >= 1 else (30, 30, 30))]
        if f["fallen"]:
            lines.append(("넘어짐", f_big, (200, 20, 20)))
        y = 18
        boxes = []
        for txt, fn, col in lines:
            bb = dr.textbbox((24, y), txt, font=fn)
            boxes.append((bb, txt, fn, col))
            y = bb[3] + 10
        x1 = max(bb[2] for bb, *_ in boxes) + 16
        dr.rectangle((10, 8, x1, y + 4), fill=(255, 255, 255, 200))
        for bb, txt, fn, col in boxes:
            dr.text((bb[0], bb[1]), txt, font=fn, fill=col)
        for i, (k, c) in enumerate(CAM.items()):
            dr.text((i * W // 2 + W // 2 - 24 - dr.textlength(c["label"], font=f_small), H - 44), c["label"], font=f_small, fill=(60, 60, 60))
        dr.line((W // 2, 0, W // 2, H), fill=(200, 200, 200), width=2)
        arr = np.asarray(img.convert("RGB"))
        proc.stdin.write(arr.tobytes())
        if n in sheet_idx:
            shots.append((f["t"], img.convert("RGB")))
    proc.stdin.close()
    proc.wait()
    r.close()
    return shots


def contact_sheet(shots, info, path: Path):
    from PIL import Image, ImageDraw
    cols = 3
    rows = int(math.ceil(len(shots) / cols))
    tw = SHEET_W // cols
    th = int(tw * H / W)
    pad = 60
    sheet = Image.new("RGB", (tw * cols, th * rows + pad), (255, 255, 255))
    dr = ImageDraw.Draw(sheet)
    dr.text((14, 12), f"{info['title']} — {info['duration_s']:.1f} s", font=_font(32), fill=(15, 15, 15))
    for k, (t, im) in enumerate(shots):
        x, y = (k % cols) * tw, pad + (k // cols) * th
        sheet.paste(im.resize((tw, th)), (x, y))
        dr.text((x + 8, y + th - 34), f"{t:.1f} s", font=_font(24), fill=(200, 20, 20))
    path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(path, optimize=True)


def one(name, P=None):
    P = P or load()
    frames, info = make(name, P)
    if frames is None:
        return info
    vis = VIS.read_text(encoding="utf-8")
    idx = list(scenes(P)[0]).index(name) + 1
    path = VID / f"{idx:02d}_{name}.mp4"
    shots = render_video(frames, info, vis, path)
    contact_sheet(shots, info, SHEETS / f"{idx:02d}_{name}.png")
    info["file"] = str(path.relative_to(ROOT))
    info["size_mb"] = round(path.stat().st_size / 1e6, 2)
    info["sheet"] = str((SHEETS / f"{idx:02d}_{name}.png").relative_to(ROOT))
    (VID / f"{idx:02d}_{name}.json").write_text(json.dumps(info, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    return info


def _one_job(name):
    t0 = time.time()
    info = one(name)
    info["wall_s"] = round(time.time() - t0, 1)
    return info


def all_videos(jobs=6, names=None, log=print):
    P = load()
    prepare(P)
    names = names or list(scenes(P)[0])
    res = {}
    import multiprocessing as mp                          # spawn: 부모가 CAD(OCP) 스레드를 띄운 뒤 fork하면 쪼그려 앉기(CAD 씀)가 멈췄다
    with ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn")) as ex:
        for info in ex.map(_one_job, names):
            res[info["name"]] = info
            log(f"{info['name']}: {info.get('duration_s')} s, 최대 {info.get('max_ratio')}, 넘어짐 {info.get('fallen')}, "
                f"{info.get('size_mb')} MB, {info.get('wall_s')} s")
    order = list(scenes(P)[0])
    allres = {}
    for f in sorted(VID.glob("[0-9][0-9]_*.json")):          # 영상마다 남긴 정보를 모은다(일부만 다시 만들어도 목록이 온전하게)
        v = json.loads(f.read_text(encoding="utf-8"))
        allres[v["name"]] = v
    allres.update(res)
    allres = {k: allres[k] for k in order if k in allres}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(allres, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    return allres


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("all", "one"))
    ap.add_argument("names", nargs="*")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    all_videos(a.jobs, a.names or None)



def table_md(res: dict) -> str:
    """영상 목록 표(보고서용): 파일, 길이, 동작, 가장 큰 관절 비, 넘어짐, 감시 막음, 관찰 지표."""
    L = ["| # | 파일 | 길이 s | 동작 | 명령 | 가장 큰 관절 비(순간 ÷ 한도) | 넘어짐 | 감시 막음 | 발 미끄러짐 최대 m/s | 가볍게 끌림 s | 손–다리 최소 mm | 머리 흔들림 RMS °/s | 크기 MB |",
         "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for k, (name, v) in enumerate(res.items(), 1):
        if v.get("skipped"):
            L.append(f"| {k} | – | – | {v['title']} | {v['skipped']} | – | – | – | – | – | – | – | – |")
            continue
        mt = v.get("metrics") or [{}]
        slip = max(m.get("foot_slip_max_mps", 0.0) for m in mt)
        scuff = sum(m.get("light_contact_moving_s", 0.0) for m in mt)
        hl = min((m.get("hand_leg_min_mm") for m in mt if m.get("hand_leg_min_mm") is not None), default=None)
        hw = max(m.get("head_rel_rate_rms_dps", 0.0) for m in mt)
        mr = v.get("max_ratio") or {}
        L.append(f"| {k} | `{Path(v.get('file', '')).name}` | {v.get('duration_s', 0):.1f} | {v['title']} | {v.get('command', '')} | "
                 f"{mr.get('joint', '–')} {mr.get('ratio', 0):.2f} | {'예' if v.get('fallen') else '아니오'} | {v.get('monitor_blocked', 0)} | "
                 f"{slip:.3f} | {scuff:.2f} | {'–' if hl is None else f'{hl:.1f}'} | {hw:.1f} | {v.get('size_mb', 0):.1f} |")
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    main()
