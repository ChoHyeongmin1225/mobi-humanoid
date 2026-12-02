"""단계 3.7(SPEC v1.12 11장): 무릎 정지턱 108° — 토크 끈 무너짐(서보끼리 닿음·정지턱 순간 토크).

    python -m sim.stage3.stage37 collapse      # 끄기 자세(safety.shutdown_pose) 10번(두 폰 × 밀기 5가지) + 참고: 서 있다 전원이 끊김 10번
                                               #   → out/reports/stage37.json 'collapse'(약 1분, spawn 일꾼)

토크 끔은 Sim.pwm_frac = 0(쓸 수 있는 토크 0 — ctrl도 0, 관절 마찰 actuators.frictionloss만)으로 하고 Sim.step_policy로 물리를 돌린다
(3.4 collapse34는 mj_step을 바로 불러 마지막 명령이 남았다). 모델은 recheck36._shutdown_model(부품 기본 형상끼리·바닥과 닿음,
영점에서 겹친 몸체 쌍과 부모–자식 링크는 뺌 — 정지턱은 MJCF 관절 한계 = 범위 ± 5°). 정지턱 순간 토크 = 물리 단계마다 그 관절의
한계 구속 힘(efc_force, 관절 축 토크 N·m)의 최댓값(방향별).
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load
from sim.stage3.gate import _clean

OUT = ROOT / "out" / "reports" / "stage37.json"
PUSHES = {"none": (0.0, 0.0), "front": (0.3, 0.0), "back": (-0.3, 0.0), "left": (0.0, 0.3), "right": (0.0, -0.3)}
START = ("shutdown", "stand")          # shutdown = 판정 대상(SPEC 11장 3.7), stand = 참고(서 있다 전원이 끊김)
LIMIT = mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT
LIMIT_T = mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON


def _load_out() -> dict:
    return json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}


def save(key, val):
    out = _load_out()
    out[key] = _clean(val)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")


def _pool(jobs):
    return ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn"))


class StopWatch:
    """물리 단계마다: 관절 한계 구속 힘(방향별 최댓값, 시각·그때 다리 각), 부품끼리 닿음(종류별 첫 시각·겹침 최대)."""

    def __init__(self, sim):
        from sim.scripts import collapse34 as c34
        self.c34 = c34
        m = sim.m
        self.jname = {m.joint(j).id: j for j in sim.joints}
        self.jadr = {j: m.jnt_qposadr[m.joint(j).id] for j in sim.joints}
        self.rng = {m.joint(j).id: tuple(m.jnt_range[m.joint(j).id]) for j in sim.joints}
        self.peak = {}                          # (관절, 'lo'|'hi') → {nm, t}
        self.hits = {}
        self.t0 = None
        self.series = []                        # (t, 무릎 정지턱 토크, 발목 피치 정지턱 토크) 왼쪽 — 그림용
        self.steps = {}                         # (관절, 방향) → 물리 단계마다 토크 목록(10 ms 평균용)
        self.n = 0
        from sim.stage3 import judge as J
        self.tlim = J.limit_map(m)              # v0.14 판정 모델 힘줄 한계

    def __call__(self, sim):
        if self.t0 is None:
            return
        m, d = sim.m, sim.d
        t = float(d.time) - self.t0
        knee_l = ank_l = 0.0
        now = {}
        for i in range(d.nefc):
            if d.efc_type[i] == LIMIT_T and int(d.efc_id[i]) in self.tlim:
                j, side = self.tlim[int(d.efc_id[i])]
                jid = m.joint(j).id
            elif d.efc_type[i] == LIMIT:
                jid = int(d.efc_id[i])
                j = self.jname.get(jid)
                if j is None:
                    continue
                q = float(d.qpos[m.jnt_qposadr[jid]])
                lo, hi = self.rng[jid]
                side = "hi" if abs(q - hi) < abs(q - lo) else "lo"
            else:
                continue
            f = abs(float(d.efc_force[i]))
            q = float(d.qpos[m.jnt_qposadr[jid]])
            k = (j, side)
            now[k] = max(now.get(k, 0.0), f)
            if f > self.peak.get(k, {"nm": 0.0})["nm"]:
                self.peak[k] = {"nm": round(f, 4), "t": round(t, 4),
                                "deg": round(math.degrees(q), 2)}
            if j == "l_knee":
                knee_l = max(knee_l, f)
            if j == "l_ankle_pitch":
                ank_l = max(ank_l, f)
        self.series.append((round(t, 4), round(knee_l, 4), round(ank_l, 4)))
        for k in set(self.steps) | set(now):
            self.steps.setdefault(k, [0.0] * self.n).append(now.get(k, 0.0))
        self.n += 1
        for c in d.contact[:d.ncon]:
            g1, g2 = c.geom1, c.geom2
            if not (self._part(m, g1) and self._part(m, g2)):     # 부품 geom(그룹 1)과 발바닥 접촉 상자(발 = 패드 자리, v0.14)
                continue
            k1, k2 = self.c34._kind(m.geom(g1).name), self.c34._kind(m.geom(g2).name)
            key = tuple(sorted((m.geom(g1).name, m.geom(g2).name)))
            pen = max(0.0, -c.dist) * 1000.0
            if key not in self.hits:
                side = "r" if key[0].startswith("r_") else "l"
                self.hits[key] = {"kinds": "-".join(sorted((k1, k2))), "first_s": round(t, 3), "max_pen_mm": 0.0,
                                  "at": {j: round(math.degrees(d.qpos[self.jadr[f"{side}_{j}"]]), 1)
                                         for j in ("hip_pitch", "knee", "ankle_pitch")}}
            h = self.hits[key]
            h["max_pen_mm"] = round(max(h["max_pen_mm"], pen), 2)


def _is_part(m, g) -> bool:
    """닿음을 세는 geom: 부품 기본 형상(그룹 1)과 발바닥 접촉 상자('_foot__sole…' — 발 고무 패드 자리, 발로 센다)."""
    return int(m.geom_group[g]) == 1 or "_foot__sole" in (m.geom(g).name or "")


StopWatch._part = staticmethod(_is_part)


NEAR_CAP = 0.006                              # 서보끼리 가장 가까운 거리를 재는 한도(m)
NEAR_NEIGHBOR = 0.001                         # 영점 자세에서 이 안인 쌍은 이웃(설계상 붙어 있음)이라 뺀다(m)


class ServoNear:
    """물리 단계마다 서보(몸체·혼·아이들러)끼리 가장 가까운 거리(mm) — 판정 ②(서보끼리 닿음 0)가 얼마나 여유 있게 통과하는지 본다(v0.15 4차).
    같은 부품·영점 자세에서 이미 1 mm 안인 이웃 쌍은 빼고, 6 mm 안으로 온 쌍만 정확히 잰다. summary() = 가장 가까운 쌍과 그때 다리 각, 3 mm 안 쌍 목록."""

    def __init__(self, sim):
        from sim.scripts import collapse34 as c34
        m = sim.m
        ids = np.array([g for g in range(m.ngeom) if int(m.geom_group[g]) == 1 and c34._kind(m.geom(g).name or "") == "servo"])
        part = [m.geom(int(g)).name.rsplit("__", 1)[0] for g in ids]
        iu, ju = np.triu_indices(len(ids), 1)
        keep = np.array([part[i] != part[j] for i, j in zip(iu, ju)], bool)
        self.ids, self.iu, self.ju, self.rb = ids, iu[keep], ju[keep], m.geom_rbound[ids]
        self.names = [m.geom(int(g)).name for g in ids]
        d0 = mujoco.MjData(m)
        mujoco.mj_forward(m, d0)
        self._ft = np.zeros(6)
        self.near0 = {(int(i), int(j)) for i, j in zip(self.iu, self.ju)
                      if mujoco.mj_geomDistance(m, d0, int(ids[i]), int(ids[j]), 2 * NEAR_NEIGHBOR, self._ft) < NEAR_NEIGHBOR}
        self.legs = [j for j in sim.joints if j[2:] in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
        self.qadr = {j: int(m.jnt_qposadr[m.joint(j).id]) for j in self.legs}
        self.rec = {}
        self.on = False
        self.t0 = 0.0

    def __call__(self, sim):
        if not self.on:
            return
        m, d = sim.m, sim.d
        p = d.geom_xpos[self.ids]
        dd = np.linalg.norm(p[self.iu] - p[self.ju], axis=1) - self.rb[self.iu] - self.rb[self.ju]
        for k in np.nonzero(dd < NEAR_CAP)[0]:
            i, j = int(self.iu[k]), int(self.ju[k])
            if (i, j) in self.near0:
                continue
            x = mujoco.mj_geomDistance(m, d, int(self.ids[i]), int(self.ids[j]), NEAR_CAP, self._ft) * 1000.0
            if x >= NEAR_CAP * 1000.0 - 1e-6:
                continue
            key = (self.names[i], self.names[j])
            if x < self.rec.get(key, {"mm": 9e9})["mm"]:
                self.rec[key] = {"mm": round(float(x), 2), "t": round(float(d.time) - self.t0, 3),
                                 "pose": {jn: round(math.degrees(float(d.qpos[a])), 1) for jn, a in self.qadr.items()}}

    def summary(self, cut_mm=3.0):
        rows = sorted(({"pair": list(k), **v} for k, v in self.rec.items()), key=lambda r: r["mm"])
        return {"min_mm": rows[0]["mm"] if rows else None, "min": rows[0] if rows else None,
                "under": [{"pair": r["pair"], "mm": r["mm"]} for r in rows if r["mm"] < cut_mm], "cap_mm": NEAR_CAP * 1000.0}

MIRROR_SWAP = ("hip_roll", "hip_yaw", "ankle_roll", "shoulder_roll", "elbow")   # x·z축 관절: 오른쪽 lo ↔ 왼쪽 hi(거울)
FOOT_GAP_CAP = 0.020                          # 발 ↔ 고관절 롤 서보 거리를 재는 한도(m)


def stop_key(joint: str, side: str) -> str:
    """관절 한계 방향 → 왼쪽 기준 정지턱 이름(오른쪽은 거울: x·z축 관절은 lo/hi를 바꾼다). 예: r_hip_roll:lo → l_hip_roll:hi."""
    if joint.startswith("r_"):
        base = joint[2:]
        if base in MIRROR_SWAP:
            side = "hi" if side == "lo" else "lo"
        return f"l_{base}:{side}"
    return f"{joint}:{side}"


def guard_geoms(P, m) -> dict:
    """모델 geom 번호 → 다리('l'|'r'): 고관절 롤 서보 가드·발목 범퍼 상자(params hip_roll_guard, 부품 상자 뒤쪽 번호)."""
    from cad.assemblies import robot as rb
    from cad.parts.stops import guard_entries
    parts = {p.name: p for p in rb.assembly(P)["parts"]}
    out = {}
    for base in ("hip_roll_link", "ankle_link"):
        n_g = len(guard_entries(P, f"l_{base}"))
        n = len(parts[f"l_{base}"].add)
        for s in ("l", "r"):
            for i in range(n - n_g, n):
                try:
                    out[m.geom(f"{s}_{base}__{i}").id] = s
                except KeyError:
                    pass
    return out


class LimitWatch:
    """물리 단계마다: 정지턱 하중(스프링 정지턱 = K × 넘은 각, 구속 정지턱 = 한계 구속 힘 — 관절·방향별 N·m), 가드 상자가 받는 접촉 힘
    (벡터 합, 다리별 N), 서보 몸체가 받는 접촉 힘(서보마다 벡터 합 N), 가드 ↔ 서보 몸체 닿음(SPEC v1.14 ②).
    summary()는 물리 단계(1 ms) 꼭대기와 10 ms 이동 평균의 최댓값 — SPEC 8장 공통 설계 하중(10 ms 평균).
    v0.15 참고 값: 정지턱마다 넘침 최대(deg)와 그때 온 관절 각(서보 틈 계산용), 정지턱에 닿는 순간의 관절 속도(rad/s)."""

    def __init__(self, sim, guards=None, foot_gap=False):
        from sim.stage3 import judge as J
        m = sim.m
        # v0.15(SPEC v1.15 8장 고관절): 발판·패드 ↔ 고관절 롤 서보 가장 가까운 거리(무너짐에서만 켠다 — 물리 단계마다 거리 계산)
        self.fgap = None
        if foot_gap:
            self.fgap = {"pairs": [], "min_mm": None, "at": None}
            for s in ("l", "r"):
                try:
                    rs = m.geom(f"{s}_hip_roll_servo__0").id
                except KeyError:
                    continue
                for g in range(m.ngeom):
                    nm = m.geom(g).name or ""
                    if (nm.startswith(f"{s}_foot__") and "sole" not in nm) or nm.startswith(f"{s}_foot_pad__"):
                        self.fgap["pairs"].append((g, rs, s))
            self._ft = np.zeros(6)
        self.jname = {m.joint(j).id: j for j in sim.joints}
        self.rng = {m.joint(j).id: tuple(m.jnt_range[m.joint(j).id]) for j in sim.joints}
        self.tlim = J.limit_map(m)                          # v0.14 판정 모델: 구속 힘줄 번호 → (관절, 방향)
        self.spr = J.spring_map(m)                          # v0.15: 스프링 힘줄 번호 → (관절, 방향, K, 정지 각)
        self.ang = {}                                       # (관절, 방향) → (qpos 주소, dof 주소, 정지 각, 부호) — 넘침·닿는 속도
        for (j, s), th in J.stop_angles(m).items():
            jid = m.joint(j).id
            self.ang[(j, s)] = (int(m.jnt_qposadr[jid]), int(m.jnt_dofadr[jid]), float(th), 1.0 if s == "hi" else -1.0)
        self.kspr = {(j, s): K for (j, s, K, th) in self.spr.values()}
        self.qadr = {j: int(m.jnt_qposadr[m.joint(j).id]) for j in sim.joints}
        self.over = {}                                      # (관절, 방향) → {deg, pose}
        self.vhit = {}                                      # (관절, 방향) → 닿는 순간 속도 최대
        self.inside = {}                                    # (관절, 방향) → 직전 단계에 넘어 있었나
        self.servo = J.servo_geoms(m)                       # geom → 서보 부품 이름
        self.servo_names = sorted(set(self.servo.values()))
        self.guards = guards or {}
        self.shelf = {}                                     # v0.15 어깨 선반 geom → 쪽('l'|'r')
        for gi in range(m.ngeom):
            nm = m.geom(gi).name or ""
            if "_shoulder_shelf__" in nm:
                self.shelf[gi] = nm[0]
        self.roll_j = {s: m.joint(f"{s}_shoulder_roll").id for s in ("l", "r")} if self.shelf else {}
        self.arm_b = {s: {m.body(f"{s}_{b}").id for b in ("shoulder", "upper_arm", "forearm")} for s in ("l", "r")} if self.shelf else {}
        self.shelf_other = {"l": [], "r": []}               # 선반이 팔 말고 다른 것(바닥 등)에서 받는 힘 N
        self.steps = {}
        self.g = {"l": [], "r": []}
        # v0.15 가드 힘을 상대로 나눔(바닥 / 서보 몸체 / 반대쪽 다리 롤 링크(cross, 4차) / 그 밖 출력물), 롤 링크 쪽 가드만
        self.gk = {k: {"l": [], "r": []} for k in ("floor", "servo", "print", "cross")}
        self.rl_geoms = {s_: {g for g in range(m.ngeom) if (m.geom(g).name or "").startswith(f"{s_}_hip_roll_link__")} for s_ in ("l", "r")}
        self.floor_g = {g for g in range(m.ngeom) if (m.geom(g).name or "") == "floor" or int(m.geom_bodyid[g]) == 0}
        self.sv = {n: [] for n in self.servo_names}
        self.guard_servo = {}                               # (서보, 가드 geom) → 겹침 최대 mm
        self.gpt = {"l": None, "r": None}                   # 가드 힘 최대 순간의 접촉점·힘(세계·롤 링크 좌표)
        self.rl = {s: m.body(f"{s}_hip_roll_link").id for s in ("l", "r")}
        self.n = 0
        self.on = False
        self.f6 = np.zeros(6)

    def __call__(self, sim):
        if not self.on:
            return
        m, d = sim.m, sim.d
        now = {}
        for i in range(d.nefc):
            ty = d.efc_type[i]
            if ty == LIMIT:
                jid = int(d.efc_id[i])
                j = self.jname.get(jid)
                if j is None:
                    continue
                q = float(d.qpos[m.jnt_qposadr[jid]])
                lo, hi = self.rng[jid]
                k = (j, "hi" if abs(q - hi) < abs(q - lo) else "lo")
            elif ty == LIMIT_T:
                k = self.tlim.get(int(d.efc_id[i]))
                if k is None:
                    continue
            else:
                continue
            now[k] = max(now.get(k, 0.0), abs(float(d.efc_force[i])))
        for k, (qa, da, th, sg) in self.ang.items():        # 넘침·닿는 속도(스프링·구속 정지턱 모두), 스프링 토크
            ov = sg * (float(d.qpos[qa]) - th)
            if ov > 0.0:
                if not self.inside.get(k, False):
                    self.vhit[k] = max(self.vhit.get(k, 0.0), abs(float(d.qvel[da])))
                self.inside[k] = True
                if k in self.kspr:
                    now[k] = self.kspr[k] * ov
                e = self.over.get(k)
                if e is None or ov > e["rad"]:
                    self.over[k] = {"rad": ov, "pose": {j: round(math.degrees(float(d.qpos[a])), 2) for j, a in self.qadr.items()}}
            else:
                self.inside[k] = False
        tq_shelf = {"l": 0.0, "r": 0.0}
        f_shelf_other = {"l": 0.0, "r": 0.0}
        gk = {k: {"l": np.zeros(3), "r": np.zeros(3)} for k in self.gk}
        gs = {"l": np.zeros(3), "r": np.zeros(3)}              # 가드 상자가 받는 접촉 힘의 벡터 합(세계, N) — 맞물린 상자끼리 서로 미는 힘은 지운다
        gp = {"l": np.zeros(3), "r": np.zeros(3)}
        gw = {"l": 0.0, "r": 0.0}
        sv = {}
        for ci in range(d.ncon):
            c = d.contact[ci]
            if c.efc_address < 0:
                continue
            g1, g2 = c.geom1, c.geom2
            s1, s2 = self.guards.get(g1), self.guards.get(g2)
            v1, v2 = self.servo.get(g1), self.servo.get(g2)
            h1, h2 = self.shelf.get(g1), self.shelf.get(g2)
            if s1 is None and s2 is None and v1 is None and v2 is None and h1 is None and h2 is None:
                continue
            mujoco.mj_contactForce(m, d, ci, self.f6)
            fw = c.frame.reshape(3, 3).T @ self.f6[:3]          # geom2가 받는 힘(세계) — geom1은 그 반대
            if (h1 is None) != (h2 is None):                    # 어깨 선반: 위팔 쪽이면 어깨 롤 축 토크(선반이 주는 정지 토크), 아니면 힘 크기
                hs = h1 if h1 is not None else h2
                ob = int(m.geom_bodyid[g2 if h1 is not None else g1])
                f_other = fw if h1 is not None else -fw
                if ob in self.arm_b[hs]:
                    jid = self.roll_j[hs]
                    tq_shelf[hs] += float(np.dot(np.cross(c.pos - d.xanchor[jid], f_other), d.xaxis[jid]))
                else:
                    f_shelf_other[hs] += float(np.linalg.norm(fw))
            if (s1 is None) != (s2 is None):
                sg_ = s1 if s1 is not None else s2
                gs[sg_] += -fw if s1 is not None else fw
                gp[sg_] += np.linalg.norm(fw) * c.pos
                gw[sg_] += float(np.linalg.norm(fw))
                gg, og = (g1, g2) if s1 is not None else (g2, g1)
                if "_hip_roll_link__" in (m.geom(gg).name or ""):   # 롤 링크 가드(덩어리·뒤판·계단)가 받는 힘을 상대로 나눔
                    kind = ("floor" if og in self.floor_g else "servo" if og in self.servo
                            else "cross" if og in self.rl_geoms["r" if sg_ == "l" else "l"] else "print")
                    gk[kind][sg_] += -fw if s1 is not None else fw
            elif s1 is not None and s2 is not None and s1 != s2 and g1 in self.rl_geoms[s1] and g2 in self.rl_geoms[s2]:
                gk["cross"][s1] += -fw                         # 두 다리 가드끼리(막이 ↔ 막이, 뒤 덩어리 ↔ 뒤 덩어리) — 전체 가드 힘에는 넣지 않는다
                gk["cross"][s2] += fw
            if v1 is not None and v1 != v2:
                sv[v1] = sv.get(v1, np.zeros(3)) - fw
            if v2 is not None and v1 != v2:
                sv[v2] = sv.get(v2, np.zeros(3)) + fw
            for sg, vv in ((s1, v2), (s2, v1)):
                if sg is not None and vv is not None:
                    key = (vv, m.geom(g1 if s1 is not None else g2).name)
                    self.guard_servo[key] = max(self.guard_servo.get(key, 0.0), round(max(0.0, -c.dist) * 1000.0, 3))
        for s in self.roll_j:                                  # 선반 하중 = 선반이 팔에 주는 어깨 롤 축 토크(N·m) — 정지턱 표의 한 줄로
            if tq_shelf[s] != 0.0:
                now[(f"{s}_shoulder_shelf", "lo")] = abs(tq_shelf[s])
            self.shelf_other[s].append(f_shelf_other[s])
        for k in set(self.steps) | set(now):
            self.steps.setdefault(k, [0.0] * self.n).append(now.get(k, 0.0))
        for s in gs:
            f = float(np.linalg.norm(gs[s]))
            self.g[s].append(f)
            if f > 0 and (self.gpt[s] is None or f > self.gpt[s]["n"]):
                pw = gp[s] / gw[s] if gw[s] > 0 else d.xpos[self.rl[s]].copy()
                R = d.xmat[self.rl[s]].reshape(3, 3)
                self.gpt[s] = {"n": round(f, 2), "dir_world": [round(x, 3) for x in gs[s] / f],
                               "pos_world_mm": [round(x * 1000.0, 2) for x in pw],
                               "dir_link": [round(float(x), 3) for x in R.T @ (gs[s] / f)],
                               "pos_link_mm": [round(float(x) * 1000.0, 2) for x in R.T @ (pw - d.xpos[self.rl[s]])]}
        for k in self.gk:
            for s in ("l", "r"):
                self.gk[k][s].append(float(np.linalg.norm(gk[k][s])))
        for n_ in self.servo_names:
            self.sv[n_].append(float(np.linalg.norm(sv[n_])) if n_ in sv else 0.0)
        if self.fgap is not None:
            fg = self.fgap
            for g, rs, s in fg["pairs"]:
                if np.linalg.norm(d.geom_xpos[g] - d.geom_xpos[rs]) - m.geom_rbound[g] - m.geom_rbound[rs] > FOOT_GAP_CAP:
                    continue
                v = mujoco.mj_geomDistance(m, d, g, rs, FOOT_GAP_CAP, self._ft) * 1000.0
                if fg["min_mm"] is None or v < fg["min_mm"]:
                    fg["min_mm"] = float(v)
                    fg["at"] = {"geom": m.geom(g).name, "t": round(float(d.time), 3),
                                **{j: round(math.degrees(float(d.qpos[m.jnt_qposadr[m.joint(f"{s}_{j}").id]])), 1)
                                   for j in ("hip_pitch", "knee", "ankle_pitch", "ankle_roll")}}
        self.n += 1

    def summary(self, dt):
        w = max(1, int(round(0.010 / dt)))

        def pk(x):
            a = np.asarray(x, float)
            if not len(a) or not a.any():
                return 0.0, 0.0
            av = float(np.convolve(a, np.ones(w) / w, mode="valid").max()) if len(a) >= w else float(a.mean())
            return float(a.max()), av
        stops = {}
        for (j, s), x in self.steps.items():
            p, a = pk(x)
            stops[f"{j}:{s}"] = {"nm": round(p, 4), "avg10_nm": round(a, 4)}
        for (j, s), e in self.over.items():
            row = stops.setdefault(f"{j}:{s}", {"nm": 0.0, "avg10_nm": 0.0})
            row.update(over_deg=round(math.degrees(e["rad"]), 3), v_hit=round(self.vhit.get((j, s), 0.0), 2), pose_at_max=e["pose"])
        guard = {}
        for s, x in self.g.items():
            p, a = pk(x)
            guard[s] = {"n": round(p, 2), "avg10_n": round(a, 2), "peak_at": self.gpt[s]}
        servo = {}
        for n_, x in self.sv.items():
            p, a = pk(x)
            if p > 0:
                servo[n_] = {"n": round(p, 2), "avg10_n": round(a, 2)}
        shelf_other = {}
        for s, x in self.shelf_other.items():
            p, a = pk(x)
            if p > 0:
                shelf_other[s] = {"n": round(p, 2), "avg10_n": round(a, 2)}
        guard_by = {}
        for k, dd in self.gk.items():
            for s, x in dd.items():
                p, a = pk(x)
                if p > 0:
                    guard_by.setdefault(k, {})[s] = {"n": round(p, 2), "avg10_n": round(a, 2)}
        extra = {}
        if self.fgap is not None:                               # 발 ↔ 롤 서보 가장 가까운 거리(mm, None = 20 mm 밖)
            extra["foot_roll_servo_gap"] = {"min_mm": None if self.fgap["min_mm"] is None else round(self.fgap["min_mm"], 2), "at": self.fgap["at"]}
        return {**extra, "stops": stops, "guard": guard, "guard_by": guard_by, "servo": servo, "shelf_other": shelf_other,
                "guard_servo": [{"servo": k[0], "guard": k[1], "max_pen_mm": v} for k, v in sorted(self.guard_servo.items())]}


_GAP_MODEL = {}


def overshoot_gaps(P, loads, min_deg=0.1):
    """넘침 최대 순간의 서보 틈(mm, stops34.servo_gaps — 그 관절과 함께 바뀌는 쌍만): loads['stops'][k]['gap_at_max_mm']을 채운다.
    넘침이 min_deg보다 작은 정지턱은 건너뛴다(참고 값 — 판정 아님)."""
    from sim.scripts import stops34 as S
    if "M" not in _GAP_MODEL:
        _GAP_MODEL["M"] = S.Model(P)
    M = _GAP_MODEL["M"]
    for k, row in (loads.get("stops") or {}).items():
        pose = row.pop("pose_at_max", None)
        if pose is None or row.get("over_deg", 0.0) < min_deg:
            continue
        j = k.split(":")[0]
        try:
            g = S.servo_gaps(M, j, pose[j], {a: b for a, b in pose.items() if a != j})
        except Exception:                                    # noqa: BLE001 — 참고 값이라 실패해도 넘어간다
            g = []
        row["gap_at_max_mm"] = g[0][0] if g else None
        row["gap_pair"] = list(g[0][1:]) if g else None
    return loads


def _apply_solref(m, solref):
    """관절 한계 구속 시간 상수: 수(모든 관절) 또는 {관절 이름(왼쪽 기준·목): 초}(오른쪽은 같은 값)."""
    if solref is None:
        return
    if isinstance(solref, dict):
        for j, tc in solref.items():
            for name in ((j,) if not j.startswith("l_") else (j, "r_" + j[2:])):
                try:
                    m.jnt_solref[m.joint(name).id, 0] = float(tc)
                except KeyError:
                    pass
    else:
        m.jnt_solref[:, 0] = float(solref)


def collapse_job(args):
    """한 번: (폰 'max'|'case', 모델 xml 글자, 밀기, 시작 자세 'shutdown'|'stand') → 결과."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.servo import Sim
    phone, xml_txt, push, start = args[:4]
    solref = args[4] if len(args) > 4 else None             # 관절 한계(정지턱) 구속 시간 상수(s): 수 또는 {관절: 초} — 기본 MuJoCo 0.02
    P = load()
    opt = g31.resolve(P, "R3")
    m = mujoco.MjModel.from_xml_string(xml_txt)
    _apply_solref(m, solref)
    sim = Sim(opt["variant"], P, None, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], gear=opt["gear"])
    arm = sim.m.dof_armature.copy()
    sim.m, sim.d = m, mujoco.MjData(m)
    sim.m.dof_armature[:] = arm
    st = sc.stand_pose(P)
    pose = dict(st)
    if start == "shutdown":
        sp = P.safety.shutdown_pose
        for s in ("l", "r"):
            pose.update({f"{s}_hip_pitch": float(sp.hip_pitch), f"{s}_knee": float(sp.knee), f"{s}_ankle_pitch": float(sp.ankle_pitch),
                         f"{s}_shoulder_roll": float(sp.shoulder_roll) * (1 if s == "l" else -1)})
    watch = StopWatch(sim)
    lw = LimitWatch(sim, guard_geoms(P, m), foot_gap=True)      # v0.13: 정지턱 10 ms 평균·가드 접촉 힘(설계 하중, SPEC v1.13 8장). v0.15: 발 ↔ 롤 서보 거리
    near = ServoNear(sim)                                          # v0.15 4차: 서보끼리 가장 가까운 거리(② 여유)
    sim.on_step = lambda s_: (watch(s_), lw(s_), near(s_))
    sim.set_pose(st)
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    hz = P.stage3.policy_hz
    for k in range(int(4.0 * hz)):                                 # 3초에 앉고 1초 버팀(서기면 4초 그대로)
        tg = sc._blend(st, pose, sc._cos(min(1.0, (k + 1) / (3.0 * hz))))
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(False)
    if sim.fallen():
        return phone, push, start, {"stood": False}
    d = sim.d
    watch.t0 = float(d.time)
    lw.on = True
    near.on, near.t0 = True, float(d.time)
    sim.pwm_frac[:] = 0.0                                          # 토크 끔: 쓸 수 있는 토크 0(ctrl 0), 관절 마찰만
    d.qvel[0] += PUSHES[push][0]
    d.qvel[1] += PUSHES[push][1]
    ext = {}
    path = []
    for k in range(int(3.0 * hz)):
        sim.command(pose)
        sim.step_policy(False)
        if k % 2 == 0 and len(path) < 60:                          # 0.04 s마다 왼다리(처음 2.4초) — 그림용
            path.append([round(math.degrees(d.qpos[m.jnt_qposadr[m.joint(f"l_{j}").id]]), 1) for j in ("hip_pitch", "knee", "ankle_pitch")])
        for j in ("l_hip_pitch", "l_knee", "l_ankle_pitch", "r_hip_pitch", "r_knee", "r_ankle_pitch"):
            v = math.degrees(d.qpos[m.jnt_qposadr[m.joint(j).id]])
            lo, hi = ext.get(j, (v, v))
            ext[j] = (min(lo, v), max(hi, v))
    ctrl_max = float(np.abs(d.ctrl).max())
    up = d.xmat[m.body("base_link").id].reshape(3, 3)[:, 2]
    rows = [{"pair": list(k), **v} for k, v in sorted(watch.hits.items())]
    peaks = {f"{j}:{s}": v for (j, s), v in sorted(watch.peak.items())}
    dt = float(m.opt.timestep)
    w = max(1, int(round(0.010 / dt)))
    for (j, s), x in watch.steps.items():                          # 10 ms 이동 평균의 최댓값(충격이 몇 ms 스파이크인지 보려고)
        a = np.asarray(x, float)
        if len(a) >= w and f"{j}:{s}" in peaks:
            peaks[f"{j}:{s}"]["avg10_nm"] = round(float(np.convolve(a, np.ones(w) / w, mode="valid").max()), 4)
            peaks[f"{j}:{s}"]["over_ms"] = round(float((a > 1e-9).sum() * dt * 1000), 1)
    return phone, push, start, {
        "stood": True, "ctrl_max_after_off": ctrl_max, "extremes": {j: [round(a, 1), round(b, 1)] for j, (a, b) in ext.items()},
        "torso_tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, float(up[2]))))), 1),
        "servo_servo": [r for r in rows if r["kinds"] == "servo-servo"],
        "servo_other": [r for r in rows if r["kinds"] == "print-servo"],
        "print_print": [r for r in rows if r["kinds"] == "print-print"],
        "stop_peaks": peaks, "loads": overshoot_gaps(P, lw.summary(float(m.opt.timestep))), "series_l": watch.series[::5], "path_l": path,
        "servo_near": near.summary()}


def models(P, mode="default", info=None):
    """두 폰 모델(가장 큰 폰 = 게이트 R3 모델, 1호기 어림 폰 = 영상 모델)의 무너짐 모델 글자와 뺀 몸체 쌍.
    mode: 'judge' = 판정 모델(v0.15 스프링 정지턱), 'constraint' = v1.14 구속 모델(참고), 'default' = MuJoCo 기본 단단함(참고),
    'legacy' = 3.7 두 번째 중간까지 그대로(발바닥 상자 자기 충돌)."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import judge as J
    from sim.stage3 import recheck36 as r36
    from sim.stage3 import video36 as v36
    var = g31.resolve(P, "R3")["variant"]
    paths = {"max": str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{var}.xml"), "case": str(v36.physics_xml(P))}
    if mode == "legacy":                                          # 3.7 두 번째 중간까지 그대로(발바닥 상자 자기 충돌, 패드 없음)
        return {k: r36._shutdown_model(p) for k, p in paths.items()}
    table = J.stop_table(P) if mode != "default" else None
    out = {}
    for k, p in paths.items():
        inf = {}
        txt = J.build_xml(P, p, mode, table, info=inf)            # default = MuJoCo 기본 단단함 + 실제 패드 모양(참고)
        out[k] = (txt, inf.get("exclude"))
        if info is not None and k == "max":
            info.update(inf)
    return out


def _bad(r):
    """SPEC 8장 공통 ②: 서보끼리 닿음, 발·발목 묶음(발목 묶음 범퍼 포함)이 고관절 롤 서보에 닿음,
    v1.14: 가드(롤 링크 가드 상자·발목 묶음 날개)에 서보 몸체가 닿음."""
    ss = [h for h in r.get("servo_servo", [])]
    fa = [h for h in r.get("servo_other", []) + r.get("print_print", [])
          if any("hip_roll_servo" in n for n in h["pair"]) and any(n[2:].startswith(("foot", "ankle_link")) for n in h["pair"])]
    gs = list((r.get("loads") or {}).get("guard_servo") or [])
    return ss, fa, gs


def servo_key(name: str) -> str:
    """서보 부품 이름 → 왼쪽 기준(오른쪽은 l_로)."""
    return "l_" + name[2:] if name.startswith("r_") else name


def merge_loads(rows, key="loads"):
    """여러 번의 LimitWatch 요약 → 정지턱(왼쪽 기준 이름)마다 1 ms 꼭대기·10 ms 평균 최대와 그 경우, 가드 힘 최대, 서보 몸체 힘 최대."""
    stops, guard, servo = {}, {"n": 0.0, "avg10_n": 0.0}, {}
    guard_by = {}
    for r in rows:
        L = r.get(key) or {}
        tag = {k: r.get(k) for k in ("phone", "push", "start") if k in r} or {"case": (r.get("case") or {}).get("dir")}
        for k, v in (L.get("stops") or {}).items():
            j, s = k.split(":")
            sk = stop_key(j, s)
            e = stops.setdefault(sk, {"nm": 0.0, "avg10_nm": 0.0})
            if v["nm"] > e["nm"]:
                e.update(nm=v["nm"], at_peak=tag)
            if v["avg10_nm"] > e["avg10_nm"]:
                e.update(avg10_nm=v["avg10_nm"], at_avg10=tag)
            if v.get("over_deg", 0.0) > e.get("over_deg", 0.0):
                e.update(over_deg=v["over_deg"], gap_at_max_mm=v.get("gap_at_max_mm"), gap_pair=v.get("gap_pair"), at_over=tag)
            if v.get("v_hit", 0.0) > e.get("v_hit", 0.0):
                e.update(v_hit=v["v_hit"])
        for s, v in (L.get("guard") or {}).items():
            if v["n"] > guard["n"]:
                guard.update(n=v["n"])
            if v["avg10_n"] > guard["avg10_n"]:
                guard.update(avg10_n=v["avg10_n"], at=dict(tag, leg=s), peak_at=v.get("peak_at"))
        for n_, v in (L.get("servo") or {}).items():
            e = servo.setdefault(servo_key(n_), {"n": 0.0, "avg10_n": 0.0})
            if v["n"] > e["n"]:
                e.update(n=v["n"])
            if v["avg10_n"] > e["avg10_n"]:
                e.update(avg10_n=v["avg10_n"], at=dict(tag, servo=n_))
        for kind, dd in (L.get("guard_by") or {}).items():
            for s, v in dd.items():
                if v["avg10_n"] > guard_by.get(kind, {}).get("avg10_n", 0.0):
                    guard_by[kind] = {"avg10_n": v["avg10_n"], "n": v["n"], "at": dict(tag, leg=s)}
    return {"stops": dict(sorted(stops.items())), "guard": guard, "guard_by": guard_by, "servo": dict(sorted(servo.items()))}


def fall_dist(rows, key="loads"):
    """넘어짐 하나하나의 10 ms 평균 최대 → 정지턱·가드·서보마다 [값](하중이 없던 넘어짐은 0) → 95번째 백분위·최대·최대인 경우.
    SPEC v1.14 8장 공통(흔한 넘어짐 기준)."""
    n = len(rows)
    acc = {"stops": {}, "guard": {}, "servo": {}}
    ref = {}
    touch = {}
    for i, r in enumerate(rows):
        L = r.get(key) or {}
        tag = {"case": (r.get("case") or {}).get("dir"), "i": (r.get("case") or {}).get("i"), "group": r.get("group")}
        for k, v in (L.get("stops") or {}).items():
            j, s = k.split(":")
            e = acc["stops"].setdefault(stop_key(j, s), [0.0] * n)
            e[i] = max(e[i], v["avg10_nm"])
            x = ref.setdefault(stop_key(j, s), {"peak_nm": 0.0, "over_deg": 0.0, "v_hit": 0.0, "gap_at_max_mm": None})
            x["peak_nm"] = max(x["peak_nm"], v.get("nm", 0.0))
            x["v_hit"] = max(x["v_hit"], v.get("v_hit", 0.0))
            if v.get("over_deg", 0.0) > x["over_deg"]:
                x.update(over_deg=v["over_deg"], gap_at_max_mm=v.get("gap_at_max_mm"), gap_pair=v.get("gap_pair"))
        g = max(((L.get("guard") or {}).get(s, {}).get("avg10_n", 0.0) for s in ("l", "r")), default=0.0)
        acc["guard"].setdefault("guard", [0.0] * n)[i] = g
        for kind, dd in (L.get("guard_by") or {}).items():       # v0.15 롤 링크 가드가 받는 힘을 상대로(바닥·서보 몸체·그 밖 출력물)
            acc["guard"].setdefault(kind, [0.0] * n)[i] = max((v.get("avg10_n", 0.0) for v in dd.values()), default=0.0)
        gsv = L.get("guard_servo") or []
        acc["guard"].setdefault("servo_touch", [0.0] * n)[i] = max((x.get("max_pen_mm", 0.0) for x in gsv), default=0.0)
        for x in gsv:
            kk = f"{x['servo'][2:]} ↔ {x['guard'][2:].split('__')[0]}"
            touch[kk] = touch.get(kk, 0) + 1
        for nm, v in (L.get("servo") or {}).items():
            e = acc["servo"].setdefault(servo_key(nm), [0.0] * n)
            e[i] = max(e[i], v["avg10_n"])
    tags = [{"dir": (r.get("case") or {}).get("dir"), "i": (r.get("case") or {}).get("i"), "group": r.get("group")} for r in rows]
    out = {}
    for kind, dd in acc.items():
        out[kind] = {}
        for k, v in sorted(dd.items()):
            a = np.asarray(v, float)
            out[kind][k] = {"p95": round(float(np.percentile(a, 95)), 4), "max": round(float(a.max()), 4),
                            "max_at": tags[int(a.argmax())], "n_loaded": int((a > 1e-6).sum()), "n": n}
            if kind == "stops" and k in ref:
                out[kind][k].update(ref[k])
    out["guard_servo_pairs"] = dict(sorted(touch.items()))        # 가드에 서보 몸체가 닿은 넘어짐 수(쌍마다) — 참고(판정 ②는 무너짐 20번)
    return out


def collapse(jobs=12, log=print, solref=None, tag=None, model="default"):
    """토크 끈 무너짐 20번(끄기 자세 10 + 서 있다 끊김 10, SPEC 10장). model: 'judge'(판정 모델, SPEC v1.15 스프링 — 판정은 이것),
    'constraint'(v1.14 구속 모델, 참고), 'default'(MuJoCo 기본, 참고 — solref로 관절 한계 시간 상수만 바꿔 볼 수 있다).
    판정 ②: 20번 모두 서보끼리 0·발과 발목 묶음 → 고관절 롤 서보 0·가드에 서보 몸체 0."""
    P = load()
    t0 = time.time()
    info = {}
    built = models(P, model if (model != "default" or tag == "collapse_default") else "legacy", info)
    todo = [(ph, built[ph][0], push, start, solref) for start in START for ph in built for push in PUSHES]
    with _pool(jobs) as ex:
        res = list(ex.map(collapse_job, todo))
    rows = []
    for phone, push, start, r in res:
        ss, fa, gs = _bad(r)
        rows.append({"phone": phone, "push": push, "start": start, **r, "bad_servo_servo": ss, "bad_foot_roll_servo": fa, "bad_guard_servo": gs})
        s1 = ", ".join(f"{h['pair'][0]}–{h['pair'][1]} {h['max_pen_mm']} mm" for h in ss) or "없음"
        s2 = ", ".join(f"{h['pair'][0]}–{h['pair'][1]} {h['max_pen_mm']} mm" for h in fa) or "없음"
        s3 = ", ".join(f"{h['servo']}–{h['guard']} {h['max_pen_mm']} mm" for h in gs) or "없음"
        L = (r.get("loads") or {}).get("stops", {})
        kn = max([v["avg10_nm"] for k, v in L.items() if k in ("l_knee:hi", "r_knee:hi")] or [0.0])
        log(f"{start:8s} {phone:4s} {push:5s} 서보끼리: {s1} | 발·발목 묶음 → 롤 서보: {s2} | 가드 ↔ 서보: {s3} | 무릎 정지턱 10 ms 평균 {kn:.2f} N·m | "
            f"무릎 최대 {max((r.get('extremes') or {}).get('l_knee', [0, 0])[1], (r.get('extremes') or {}).get('r_knee', [0, 0])[1]):.1f}° | "
            f"끈 뒤 ctrl {r.get('ctrl_max_after_off')}")
    by = {st: merge_loads([r for r in rows if r["start"] == st]) for st in START}
    nr = [dict(r["servo_near"]["min"], case={k: r[k] for k in ("start", "phone", "push")}) for r in rows if (r.get("servo_near") or {}).get("min")]
    nr.sort(key=lambda e: e["mm"])
    near = {"min_mm": nr[0]["mm"] if nr else None, "closest": nr[:3], "n_under_3mm": sum(e["mm"] < 3.0 for e in nr), "cap_mm": NEAR_CAP * 1000.0}
    bad = lambda r: bool(r["bad_servo_servo"] or r["bad_foot_roll_servo"] or r["bad_guard_servo"])
    ok = bool(all(r.get("stood") and not bad(r) for r in rows))
    out = {"model": model, "pushes_mps": {k: list(v) for k, v in PUSHES.items()}, "exclude": {k: v[1] for k, v in built.items()}, "rows": rows,
           "loads": by, "loads_all": merge_loads(rows), "pass": ok, "n_bad": sum(bad(r) for r in rows),
           "n_bad_servo_servo": sum(bool(r["bad_servo_servo"]) for r in rows), "n_bad_foot_roll_servo": sum(bool(r["bad_foot_roll_servo"]) for r in rows),
           "n_bad_guard_servo": sum(bool(r["bad_guard_servo"]) for r in rows), "servo_near": near,
           "solref_limit_s": solref, "judge_info": {k: v for k, v in info.items() if k != "exclude"} if info else None,
           "seconds": round(time.time() - t0, 1)}
    key = tag or (f"collapse_{model}" if model != "default" else
                  ("collapse" if solref is None else (f"collapse_solref{solref:g}" if not isinstance(solref, dict) else "collapse_matched")))
    save(key, out)
    log(f"[{time.time() - t0:4.0f}s] {key}: 20번 서보끼리 0·발과 발목 묶음 → 롤 서보 0·가드 ↔ 서보 0: {ok} (걸린 번 {out['n_bad']}: "
        f"서보끼리 {out['n_bad_servo_servo']}·롤 서보 {out['n_bad_foot_roll_servo']}·가드 ↔ 서보 {out['n_bad_guard_servo']})")
    if nr:
        log(f"    서보끼리 가장 가까운 거리(이웃 쌍 뺌): {nr[0]['mm']} mm {nr[0]['pair']} — {nr[0]['case']}, 3 mm 안으로 지나간 번 {near['n_under_3mm']}")
    return out


def matched_solref(P, log=print):
    """'정지턱 처짐 계산에 맞춘 관절 한계 단단함'(SPEC v1.13 10장): 정지턱마다 K = 설계 하중 × 닿는 반지름 ÷ 처짐(stops34 표),
    MuJoCo 관절 한계의 정적 강성 ≈ I_eff ÷ ((1 − d) · tc²)(solimp d = 0.95, dampratio 1, I_eff = 1 ÷ dof_invweight0)에서
    tc = √(I_eff ÷ (0.05 K)). 관절마다 한 값이라 두 방향 중 무너짐·넘어짐 10 ms 평균 하중이 큰 쪽(없으면 +)의 값을 쓴다.
    처짐 0(판 속 받침 등)이면 MuJoCo 하한 2 × 물리 단계."""
    from sim.scripts import stops34 as S
    M = S.Model(P)
    R = S.check(P, knee_scan=False)
    loads = (_load_out().get("loads") or {}).get("stops", {})
    m3 = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / "robot_stage3_xmc.xml"))   # 무너짐과 같은 모델(서보 armature 포함)
    dt = float(m3.opt.timestep)
    imp = float(m3.jnt_solimp[0, 1])
    per = {}
    for r in R["rows"]:
        f = r.get("forces") or []
        if r.get("stop") is None or not f or r["joint"].startswith("l_shoulder_pitch") and per.get((r["joint"], r["dir"])):
            continue
        if not any("stress_mpa" in x for ff in f for x in ff.get("rows", [])):
            continue                                              # 정지턱 상자 없이 원래 닿는 곳(발목 발끝 듦) — 처짐 계산이 없어 MuJoCo 기본 그대로
        rad = float(f[0]["r_mm"])
        dfl = max([x.get("deflect_mm", 0.0) or 0.0 for ff in f for x in ff.get("rows", [])] or [0.0])
        T = float(r["stall_nmm"]) / 1000.0
        K = T * rad / dfl if dfl > 1e-6 else math.inf
        jid = m3.joint(r["joint"]).id
        I = 1.0 / float(m3.dof_invweight0[m3.jnt_dofadr[jid]])
        tc = 2 * dt if not math.isfinite(K) else max(2 * dt, math.sqrt(I / ((1 - imp) * K)))
        per[(r["joint"], r["dir"])] = {"K_nm_rad": None if not math.isfinite(K) else round(K, 1), "I_eff": round(I, 6),
                                       "r_mm": rad, "deflect_mm": round(dfl, 4), "design_nm": T, "tc_s": round(tc, 4)}
    out, pick = {}, {}
    for (j, d_), v in per.items():
        side = "hi" if d_ == "+" else "lo"
        L = loads.get(f"{j}:{side}", {}).get("avg10_nm", 0.0)
        cur = pick.get(j)
        if cur is None or L > cur[0] or (L == cur[0] and d_ == "+"):
            pick[j] = (L, d_, v["tc_s"])
    for j, (L, d_, tc) in pick.items():
        side = "hi" if d_ == "+" else "lo"
        other = "lo" if side == "hi" else "hi"
        if loads.get(f"{j}:{other}", {}).get("avg10_nm", 0.0) > L and (j, "-" if d_ == "+" else "+") not in per:
            continue                                              # 하중이 큰 쪽에 처짐 계산이 없으면 그 관절은 기본 그대로
        out[j] = tc
    log("정지턱 처짐에 맞춘 관절 한계 시간 상수(s, 나머지는 MuJoCo 기본 0.02): " + ", ".join(f"{j} {tc:g}({pick[j][1]})" for j, tc in sorted(out.items())))
    return out, {f"{j}:{d_}": v for (j, d_), v in per.items()}, {j: pick[j][1] for j in pick}


# ================================================================ 넘어짐 머리 반사 네 묶음(SPEC v1.12 10장)
def _fall_job(args):
    tag, case = args[:2]
    solref = args[2] if len(args) > 2 else None
    xml = args[3] if len(args) > 3 else None
    from sim.stage3 import head36 as h36
    P = load()
    r, _ = h36.fall_run(P, case, True, xml=xml or h36.fall_xml(P), limits=True, solref=solref)
    r["group"] = tag
    return tag, r


def fall_model(P, model):
    """넘어짐 모델 파일: '3.6' = 바닥만 닿는 3.6 모델(head36.fall_xml), 'judge'·'constraint'·'default' = 판정 모델 계열(부품끼리 닿음)."""
    from sim.stage3 import head36 as h36
    from sim.stage3 import judge as J
    if model == "3.6":
        return h36.fall_xml(P), {}
    info = {}
    src = ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{h36.sv_variant(P)}.xml"
    return J.write(P, src, f"stage37_fall_{model}_{h36.sv_variant(P)}", model, info=info), info


def fall_groups(P):
    """앞·뒤·옆 40번(3.6과 같은 경우), 다른 씨앗 160번, 고개 정면 48번, 정면 근처 숙인 고개 96번(recheck36과 같은 씨앗)."""
    from sim.stage3 import head36 as h36
    from sim.stage3 import recheck36 as r36
    rc = P.stage3.head36.recheck
    return {"main40": h36.fall_cases(P), "extra160": h36.fall_cases(P, n=int(rc.extra_n), seed=int(rc.extra_seed)),
            "zero48": r36.center_cases(P, zero=True), "center96": r36.center_cases(P)}


def _dist(v):
    v = [x for x in v if x is not None]
    if not v:
        return None
    return {"min": round(float(np.min(v)), 3), "median": round(float(np.median(v)), 3), "max": round(float(np.max(v)), 3)}


def fall_stats(rows):
    fell = [r for r in rows if r["fell"]]
    ph = [r for r in fell if r["phone_hits"]]
    out = {"n": len(rows), "fell": len(fell), "screen_first": sum(r["screen_first"] for r in rows),
           "screen_first_spec": sum(r.get("screen_first_spec", False) for r in rows),
           "screen_any": sum(any(f_ == "screen" for _, f_ in r["phone_hits"]) for r in rows),
           "screen_any_spec": sum(r.get("screen_any_spec", False) for r in rows), "phone_touch": len(ph),
           "contact_screen_down_max": max([r["contact_screen_down_max"] for r in ph if r.get("contact_screen_down_max") is not None] or [None],
                                          key=lambda x: -9 if x is None else x),
           "pre_impact_n_max": round(max([r["phone_pre_impact_n"] for r in fell] or [0.0]), 2)}
    by = {}
    for r in rows:
        b = by.setdefault(r["case"]["dir"], {"n": 0, "phone_touch": 0, "screen_first_spec": 0})
        b["n"] += 1
        b["phone_touch"] += bool(r["phone_hits"])
        b["screen_first_spec"] += bool(r.get("screen_first_spec"))
    out["by_dir"] = by
    win = [r["after_phone"] for r in ph if r.get("after_phone")]
    out["after_phone"] = {k: _dist([w[k] for w in win]) for k in ("neck_pan_ratio", "neck_tilt_ratio", "holder_n", "holder_pull_n",
                                                                  "holder_push_n", "holder_shear_n", "floor_n")} if win else None
    wb = {}
    for r in ph:
        if r.get("after_phone"):
            d_ = wb.setdefault(r["case"]["dir"], [])
            d_.append(r["after_phone"])
    out["after_phone_by_dir"] = {k: {kk: _dist([w[kk] for w in v]) for kk in ("neck_pan_ratio", "neck_tilt_ratio", "holder_n")}
                                 for k, v in wb.items()}
    return out


def falls(jobs=12, log=print, solref=None, tag=None, model="3.6"):
    """넘어짐 반사 네 묶음(344번). model '3.6'(바닥만 닿음 — 화면 판정), 'judge'(판정 모델: 부품끼리·처짐 맞춤 — 화면 판정·하중),
    'constraint'·'default'(판정 모델 계열 참고 표). 하중은 넘어짐마다 10 ms 평균 최대 → 95번째 백분위·최대(fall_dist)."""
    P = load()
    t0 = time.time()
    xml, info = fall_model(P, model)                              # 공용 모델 파일을 먼저 한 번(일꾼 경쟁 없이)
    G = fall_groups(P)
    todo = [(g, c, solref, xml) for g, cs in G.items() for c in cs]
    with _pool(jobs) as ex:
        res = list(ex.map(_fall_job, todo, chunksize=2))
    sets = {}
    for g, r in res:
        sets.setdefault(g, []).append(r)
    st = {g: fall_stats(v) for g, v in sets.items()}
    for g, s in st.items():
        ap = s["after_phone"] or {}
        log(f"[{time.time() - t0:4.0f}s] {g:9s}: 넘어짐 {s['fell']}/{s['n']}, 화면 먼저(3.6 정의 {s['screen_first']}·SPEC 정의 {s['screen_first_spec']}), "
            f"화면 닿음 {s['screen_any']}·{s['screen_any_spec']}, 폰 닿음 {s['phone_touch']}, 닿을 때 화면 아래 최대 {s['contact_screen_down_max']}, "
            f"닿은 뒤 0.3 s 목 순간 비 팬 {(ap.get('neck_pan_ratio') or {}).get('max')}·틸트 {(ap.get('neck_tilt_ratio') or {}).get('max')}, "
            f"받침–폰 반력 {(ap.get('holder_n') or {}).get('max')} N")
    sf = P.safety.fall
    out = {"detect_deg": float(sf.detect_deg), "neck_reflex_tilt": float(sf.neck_reflex_tilt), "speed": str(sf.speed),
           "center_rule": str(sf.center_rule), "groups": st, "rows": {g: v for g, v in sets.items() if g == "main40"},
           "loads": merge_loads([r for v in sets.values() for r in v]),
           "dist": fall_dist([r for v in sets.values() for r in v]), "model": model,
           "judge_info": {k: v for k, v in info.items() if k != "exclude"} if info else None,
           "pass": bool(all(s["screen_first"] == 0 and s["screen_first_spec"] == 0 for s in st.values())),
           "seconds": round(time.time() - t0, 1)}
    out["solref_limit_s"] = solref
    key = tag or (f"falls_{model}" if model != "3.6" else ("falls" if solref is None else f"falls_solref{solref:g}"))
    save(key, out)
    log(f"{key}: 넘어짐 네 묶음 화면이 먼저 닿음 0: {out['pass']}")
    return out


CASES = (("shutdown_collapse", "collapse", "shutdown"), ("standing_power_loss", "collapse", "stand"), ("fall_sets", "falls", None))


def design_loads(log=print):
    """SPEC v1.13 8장 공통 설계 하중: 정지턱마다 서보 토크(stops34.design_torque)와 세 경우(끄기 자세 무너짐·서 있다 끊김·넘어짐 묶음)의
    10 ms 평균 최대 중 큰 값. 1 ms 꼭대기와 단단한 접촉(관절 한계 5 ms)의 10 ms 평균은 같이 적는다(쓰지 않음). 가드는 접촉 힘(N)."""
    from sim.scripts import stops34 as S
    P = load()
    out = _load_out()
    table, guard = {}, {}
    for name, src, start in CASES:
        for var, suffix in (("default", ""), ("stiff5", "_solref0.005")):
            blk = out.get(src + suffix)
            if not blk:
                continue
            L = blk["loads"][start] if start else blk["loads"]
            for k, v in L["stops"].items():
                e = table.setdefault(k, {})
                e[f"{name}/{var}"] = {"avg10_nm": v["avg10_nm"], "peak_nm": v["nm"]}
            g = L["guard"]
            guard[f"{name}/{var}"] = {"avg10_n": g["avg10_n"], "peak_n": g["n"], "at": g.get("at")}
    rows = {}
    for k, e in sorted(table.items()):
        j, s = k.split(":")
        label, tq = S.design_torque(P, j)
        dflt = {c: v for c, v in e.items() if c.endswith("/default")}
        a10 = max([v["avg10_nm"] for v in dflt.values()] or [0.0])
        case = max(dflt, key=lambda c: dflt[c]["avg10_nm"]).split("/")[0] if dflt else None
        rows[k] = {"servo": label, "servo_nm": tq, "avg10_max_nm": round(a10, 3), "from": case, "design_nm": round(max(tq, a10), 3),
                   "peak_max_nm": round(max([v["peak_nm"] for v in dflt.values()] or [0.0]), 3),
                   "stiff5_avg10_max_nm": round(max([v["avg10_nm"] for c, v in e.items() if c.endswith("/stiff5")] or [0.0]), 3),
                   "cases": e}
        log(f"{k:22s} 서보 {tq:4.2f} | 10 ms 평균 최대 {a10:5.2f} ({case}) → 설계 {max(tq, a10):5.2f} N·m | 1 ms {rows[k]['peak_max_nm']:5.2f} | "
            f"단단(5 ms) 10 ms {rows[k]['stiff5_avg10_max_nm']:5.2f}")
    gd = {c: v for c, v in guard.items() if c.endswith("/default")}
    gmax = max(gd.values(), key=lambda v: v["avg10_n"]) if gd else None
    res = {"stops": rows, "guard": guard, "guard_design_n": None if gmax is None else gmax["avg10_n"], "guard_from": gmax}
    save("loads", res)
    log(f"가드 접촉 힘 10 ms 평균 최대 {res['guard_design_n']} N ({(gmax or {}).get('at')})")
    return res


def judge_loads(log=print, models=("judge", "constraint", "default"), save_key="loads14"):
    """SPEC v1.14 8장 공통(흔한 넘어짐 기준): 정지턱마다 판정 모델의 무너짐 20번 10 ms 평균 최대(설계 = 서보 토크와 큰 쪽) → 응력 비 ≤ 1·
    처짐 < 서보 틈, 넘어짐 네 묶음 95번째 백분위 → 비 ≤ 1·처짐 < 서보 틈, 가장 나쁜 넘어짐 → 비 ≤ 1.5. 응력 비·처짐은 stops34 설계 하중
    값에 하중 비를 곱한다(선형). 'constraint'(v1.14)·'default'는 참고. 가드는 judge.guard_k, 서보 몸체 힘은 표만.
    참고 열(v0.15): 스프링 토크 꼭대기, 닿는 순간 관절 속도, 넘침 최대와 그때 서보 틈(무너짐·넘어짐 가운데 큰 쪽)."""
    from sim.stage3 import judge as J
    P = load()
    out = _load_out()
    rm = P.safety.stop_load.ratio_max
    table = J.stop_table(P)
    res = {"ratio_max": {k: float(v) for k, v in rm.items()}, "stops": {}, "guard": {}, "servo": {}, "models": {}}
    for mdl in models:
        c = out.get(f"collapse_{mdl}")
        f = out.get(f"falls_{mdl}")
        res["models"][mdl] = {"collapse": bool(c), "falls": bool(f)}
        if not c or not f:
            continue
        cl = c["loads_all"]
        fd = f["dist"]
        for k, row in table.items():
            T = row["design_nm"]
            Lc = (cl["stops"].get(k) or {}).get("avg10_nm", 0.0)
            Lp = (fd["stops"].get(k) or {}).get("p95", 0.0)
            Lm = (fd["stops"].get(k) or {}).get("max", 0.0)
            e = res["stops"].setdefault(k, {"servo_nm": T, "ratio_at_servo": row["ratio"], "deflect_at_servo_mm": row["deflect_mm"],
                                             "servo_gap_mm": row["servo_gap_mm"], "shape": row["shape"], "r_mm": row["r_mm"]})
            q = {"collapse_max_nm": round(Lc, 3), "falls_p95_nm": round(Lp, 3), "falls_max_nm": round(Lm, 3),
                 "collapse_at": (cl["stops"].get(k) or {}).get("at_avg10"), "falls_max_at": (fd["stops"].get(k) or {}).get("max_at")}
            cs, fs = cl["stops"].get(k) or {}, fd["stops"].get(k) or {}
            big = cs if cs.get("over_deg", 0.0) >= fs.get("over_deg", 0.0) else fs
            q.update(peak_nm=round(max(cs.get("nm", 0.0), fs.get("peak_nm", 0.0)), 3), v_hit=round(max(cs.get("v_hit", 0.0), fs.get("v_hit", 0.0)), 2),
                     over_deg=round(big.get("over_deg", 0.0), 3), gap_at_max_mm=big.get("gap_at_max_mm"), gap_pair=big.get("gap_pair"),
                     kind=((c.get("judge_info") or {}).get("limits") or {}).get(k, {}).get("kind"))
            if row["ratio"] is not None and T > 0:
                rc = row["ratio"] * max(T, Lc) / T
                rp = row["ratio"] * Lp / T
                rx = row["ratio"] * Lm / T
                dc = (row["deflect_mm"] or 0.0) * max(T, Lc) / T
                dp = (row["deflect_mm"] or 0.0) * Lp / T
                gap = row["servo_gap_mm"]
                q.update(ratio_collapse=round(rc, 3), ratio_p95=round(rp, 3), ratio_max=round(rx, 3), deflect_collapse_mm=round(dc, 4),
                         deflect_p95_mm=round(dp, 4),
                         ok=bool(rc <= float(rm.collapse_max) + 1e-9 and rp <= float(rm.falls_p95) + 1e-9 and rx <= float(rm.falls_max) + 1e-9
                                 and (gap is None or (dc < gap and dp < gap))))
                if row.get("vert_gap_mm") is not None:       # 어깨 선반: 끝의 위아래 처짐 < 어깨 피치 서보 밑 틈(무너짐 최대·넘어짐 95%)
                    vc = row["vert_deflect_mm"] * max(T, Lc) / T
                    vp = row["vert_deflect_mm"] * Lp / T
                    q.update(vert_collapse_mm=round(vc, 3), vert_p95_mm=round(vp, 3), vert_max_mm=round(row["vert_deflect_mm"] * Lm / T, 3),
                             vert_gap_mm=row["vert_gap_mm"], ok=bool(q["ok"] and vc < row["vert_gap_mm"] and vp < row["vert_gap_mm"]))
                if row.get("contact"):
                    q["kind"] = "contact"
            else:
                q.update(ok=False, note="정지턱 상자 없음(처짐·응력 계산 없음)")
            e[mdl] = q
        gc = max((v.get("avg10_n", 0.0) for v in [cl["guard"]]), default=0.0)
        gp, gm = fd["guard"].get("guard", {}).get("p95", 0.0), fd["guard"].get("guard", {}).get("max", 0.0)
        g = {"collapse_max_n": gc, "falls_p95_n": gp, "falls_max_n": gm, "collapse_peak_at": cl["guard"].get("peak_at"),
             "collapse_at": cl["guard"].get("at"), "falls_max_at": fd["guard"].get("guard", {}).get("max_at")}
        if mdl == "judge":
            for nm, F in (("collapse", gc), ("p95", gp), ("max", gm)):
                g[f"calc_{nm}"] = J.guard_k(P, max(F, 1e-3))
        # v0.15: 롤 링크 가드가 받는 힘을 상대로 나눔 — 바닥(덩어리·뒤판 계산 guard_floor), 서보 몸체(표만 — 닿으면 안 되는 것), 그 밖 출력물(날개 등, guard_k)
        by = {}
        for kind in ("floor", "servo", "print", "cross"):       # cross(4차) = 반대쪽 다리 롤 링크(막이·옆판·뒤 덩어리끼리) — 판 두께 방향 누름이라 표만
            e = {"collapse_max_n": (cl.get("guard_by", {}).get(kind) or {}).get("avg10_n", 0.0),
                 "collapse_at": (cl.get("guard_by", {}).get(kind) or {}).get("at"),
                 "falls_p95_n": fd["guard"].get(kind, {}).get("p95", 0.0), "falls_max_n": fd["guard"].get(kind, {}).get("max", 0.0),
                 "falls_max_at": fd["guard"].get(kind, {}).get("max_at"), "falls_n_loaded": fd["guard"].get(kind, {}).get("n_loaded", 0)}
            if mdl == "judge" and kind == "floor":
                for nm in ("collapse_max_n", "falls_p95_n", "falls_max_n"):
                    e["calc_" + nm[:-2]] = J.guard_floor(P, max(e[nm], 1e-3))
            if mdl == "judge" and kind == "print":
                for nm in ("collapse_max_n", "falls_p95_n", "falls_max_n"):
                    e["calc_" + nm[:-2]] = J.guard_k(P, max(e[nm], 1e-3))
            by[kind] = e
        g["by"] = by
        g["servo_touch"] = {"falls_n": fd["guard"].get("servo_touch", {}).get("n_loaded", 0), "falls_total": fd["guard"].get("servo_touch", {}).get("n", 0),
                            "max_pen_mm": fd["guard"].get("servo_touch", {}).get("max", 0.0), "pairs": fd.get("guard_servo_pairs", {})}
        res["guard"][mdl] = g
        for nm in sorted(set(cl.get("servo", {})) | set(fd.get("servo", {}))):
            s = res["servo"].setdefault(nm, {})
            s[mdl] = {"collapse_max_n": (cl.get("servo", {}).get(nm) or {}).get("avg10_n", 0.0),
                      "falls_p95_n": (fd.get("servo", {}).get(nm) or {}).get("p95", 0.0),
                      "falls_max_n": (fd.get("servo", {}).get(nm) or {}).get("max", 0.0),
                      "collapse_at": (cl.get("servo", {}).get(nm) or {}).get("at"),
                      "falls_max_at": (fd.get("servo", {}).get(nm) or {}).get("max_at")}
    bad = [k for k, v in res["stops"].items() if not (v.get("judge") or {}).get("ok", False)]
    res["over"] = bad
    save(save_key, res)
    for k, v in res["stops"].items():
        q = v.get("judge") or {}
        log(f"{k:22s} 서보 {v['servo_nm']:4.2f} | 무너짐 {q.get('collapse_max_nm', 0):5.2f} 넘어짐 p95 {q.get('falls_p95_nm', 0):5.2f} 최대 {q.get('falls_max_nm', 0):5.2f} N·m | "
            f"비 {q.get('ratio_collapse')}·{q.get('ratio_p95')}·{q.get('ratio_max')} 처짐 {q.get('deflect_collapse_mm')}·{q.get('deflect_p95_mm')} / 틈 {v['servo_gap_mm']} "
            f"{'✓' if q.get('ok') else '✗'}")
    log(f"넘는 정지턱 {len(bad)}곳: {bad}")
    gj = res["guard"].get("judge") or {}
    log(f"가드: 무너짐 {gj.get('collapse_max_n')} N, 넘어짐 p95 {gj.get('falls_p95_n')}·최대 {gj.get('falls_max_n')} N")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("collapse", "falls", "loads", "matched", "judge", "loads14"))
    ap.add_argument("--jobs", type=int, default=12)
    ap.add_argument("--solref", type=float, default=None, help="정지턱(관절 한계) 구속 시간 상수 s(기본 MuJoCo 0.02). 5 ms = 단단한 접촉 참고")
    ap.add_argument("--model", default=None, help="collapse: default|judge|constraint, falls: 3.6|judge|constraint|default")
    ap.add_argument("--tag", default=None, help="저장 키(기본: collapse_모델·falls_모델)")
    a = ap.parse_args()
    if a.what == "collapse":
        collapse(a.jobs, solref=a.solref, model=a.model or "default", tag=a.tag)
    elif a.what == "falls":
        falls(a.jobs, solref=a.solref, model=a.model or "3.6", tag=a.tag)
    elif a.what == "judge":                                       # v0.14: 판정 모델 한 벌(무너짐 judge·half·default + 넘어짐 3.6·judge·half·default) → 하중 표
        for mdl in ("judge", "constraint", "default"):
            collapse(a.jobs, model=mdl, tag=None if mdl != "default" else "collapse_default")
        for mdl in ("judge", "3.6", "constraint", "default"):
            falls(a.jobs, model=mdl)
        judge_loads()
    elif a.what == "loads14":
        judge_loads()
    elif a.what == "loads":
        design_loads()
    elif a.what == "matched":                                     # 정지턱 처짐 계산에 맞춘 관절 한계 단단함으로 20번
        mp_, per, pick = matched_solref(load())
        save("matched_solref", {"tc_s": mp_, "per_stop": per, "picked_dir": pick})
        collapse(a.jobs, solref=mp_, tag="collapse_matched")


if __name__ == "__main__":
    main()
