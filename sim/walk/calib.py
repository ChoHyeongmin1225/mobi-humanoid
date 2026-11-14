"""W1: 속도 예산 모델(sim.walk.budget)을 걸음 속도가 알려진 다른 로봇으로 맞춰 본다(W0에서 넘긴 일).

    python -m sim.walk.calib run      # OP3·OP2를 같은 기준 동작·역동역학으로 → out/reports/walk_w1_calib.json

다른 로봇은 치수·질량·서보 값만으로 만든 단순 MJCF(몸통 한 덩어리 + 다리 마디, 관절 이름·축·부호는 이 로봇과 같게)로 계산한다.
- OP3(XM430-W350): 대본 보행 0.20, RL 가상 0.51·실물 0.57 m/s → 웅크린 걸음 천장과 견준다.
- OP2(MX-28): Dr. GUERO의 편 무릎 뒤꿈치-앞꿈치 걸음 0.17~0.23 m/s(걸음 0.6 s) → 그 걸음이 예산 안에 드는지, 편 무릎 천장은 어디인지.
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp

import mujoco
import numpy as np

from cad import ROOT
from sim import ik, walk
from sim.stage3.scenarios import LEG
from sim.walk import budget as B

OUT = ROOT / "out" / "reports" / "walk_w1_calib.json"
GRAV = 9.81


def _mjcf(r: dict) -> str:
    t, s, h, hy = r["thigh"], r["shin"], r["ankle_h"], r["hip_y"]
    lm = r["leg_mass"]
    x0, x1 = r["sole"]
    legs = ""
    for side, sg in (("l", 1), ("r", -1)):
        legs += f"""
      <body name="{side}_hip_yaw_link" pos="0 {sg * hy} 0"><joint name="{side}_hip_yaw" axis="0 0 1"/>
        <geom type="sphere" size="0.01" mass="0.01"/>
        <body name="{side}_hip_roll_link"><joint name="{side}_hip_roll" axis="1 0 0"/>
          <geom type="sphere" size="0.015" mass="{lm['hip']}"/>
          <body name="{side}_thigh"><joint name="{side}_hip_pitch" axis="0 1 0"/>
            <geom type="capsule" size="0.012" fromto="0 0 0 0 0 {-t}" mass="{lm['thigh']}"/>
            <body name="{side}_shin" pos="0 0 {-t}"><joint name="{side}_knee" axis="0 1 0"/>
              <geom type="capsule" size="0.012" fromto="0 0 0 0 0 {-s}" mass="{lm['shin']}"/>
              <body name="{side}_ankle_link" pos="0 0 {-s}"><joint name="{side}_ankle_pitch" axis="0 1 0"/>
                <geom type="sphere" size="0.015" mass="{lm['ankle']}"/>
                <body name="{side}_foot"><joint name="{side}_ankle_roll" axis="1 0 0"/>
                  <geom type="box" pos="{(x0 + x1) / 2} 0 {-h + 0.004}" size="{(x1 - x0) / 2} 0.03 0.004" mass="{lm['foot']}"/>
                </body></body></body></body></body></body>"""
    acts = "".join(f'<motor name="{sd}_{j}" joint="{sd}_{j}"/>' for sd in ("l", "r") for j in LEG)
    return f"""<mujoco model="generic_biped"><option timestep="0.001"/><default><joint armature="0.005"/><geom contype="0" conaffinity="0"/></default>
  <worldbody><body name="base_link" pos="0 0 {t + s + h}"><freejoint name="root"/>
      <geom type="box" pos="0 0 {r['torso']['z']}" size="0.04 0.06 0.06" mass="{r['torso']['mass']}"/>{legs}
  </body></worldbody><actuator>{acts}</actuator></mujoco>"""


class GenericModel:
    """sim.walk.budget.Model과 같은 얼굴(plan·dynamics·evaluate가 쓰는 것만)."""

    def __init__(self, r: dict):
        self.r = r
        self.m = mujoco.MjModel.from_xml_string(_mjcf(r))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.joints = [m.actuator(i).name for i in range(m.nu)]
        self.qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in self.joints])
        self.vadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in self.joints])
        self.foot = {s: m.body(f"{s}_foot").id for s in ("l", "r")}
        self.root = m.body("base_link").id
        self.mass = float(m.body_subtreemass[self.root])
        self.h, self.hy, self.rp = r["ankle_h"], r["hip_y"], 0.0
        self.L1, self.L2 = r["thigh"] * 1000.0, r["shin"] * 1000.0
        self.G = {s: {"H_r": np.array([0.0, (1 if s == "l" else -1) * r["hip_y"] * 1000.0, 0.0]), "roll_pitch": np.zeros(3), "thigh": self.L1,
                      "shin": self.L2, "ankle_roll": np.zeros(3), "sole": np.array([0.0, 0.0, -r["ankle_h"] * 1000.0])} for s in ("l", "r")}
        self.arms = {}
        self.sole = tuple(r["sole"])
        self.leg = r["thigh"] + r["shin"] + r["ankle_h"]
        lo = {"hip_yaw": -60, "hip_roll": -45, "hip_pitch": -110, "knee": 0, "ankle_pitch": -80, "ankle_roll": -45}
        hi = {"hip_yaw": 60, "hip_roll": 45, "hip_pitch": 60, "knee": 140, "ankle_pitch": 80, "ankle_roll": 45}
        self.lo = np.array([lo[j[2:]] for j in self.joints], float)
        self.hi = np.array([hi[j[2:]] for j in self.joints], float)
        sv = r["servo"]
        sc = sv["volts"] / sv["v_ref"]
        n = len(self.joints)
        self._lim = {"stall": np.full(n, sv["stall"] * sc), "w0": np.full(n, sv["rpm"] * 2 * math.pi / 60 * sc), "cap": np.full(n, np.inf)}
        self.volts = sv["volts"]

    def limits(self, option):
        return self._lim

    def _stand(self, knee):
        return {f"{s}_{j}": v for s in ("l", "r") for j, v in (("hip_pitch", -knee / 2), ("knee", knee), ("ankle_pitch", -knee / 2))}

    def stand_height(self, knee_deg):
        f = ik.fk(self.G["l"], [0, 0, -knee_deg / 2, knee_deg, -knee_deg / 2, 0])
        z = -f["sole"][2] / 1000.0
        c = self.com(np.array([0.0, 0.0, z]), self._stand(knee_deg))
        return z, c[:2].copy(), float(c[2])

    def set_q(self, pelvis, joints_deg):
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[:3] = pelvis
        for j, v in joints_deg.items():
            d.qpos[self.m.jnt_qposadr[self.m.joint(j).id]] = math.radians(v)
        return d.qpos.copy()

    def com(self, pelvis, joints_deg):
        self.set_q(pelvis, joints_deg)
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        return self.d.subtree_com[self.root].copy()


def human_step(v, L):
    h = walk.cfg()["human"]["alexander"]
    return 0.5 * h["a"] * (v * v / (GRAV * L)) ** h["b"] * L


def _ceil(args):
    name, fam, kw = args
    C = walk.cfg()["calib"]
    M = GenericModel(C["robots"][name])
    vs = [round(x, 3) for x in np.arange(C["v"][0], C["v"][1] + 1e-9, C["v"][2])]
    best = {"core": None, "full": None}
    miss = 0
    for v in vs:
        found = {"core": None, "full": None}
        for k in C["step_k"]:
            for d in C["d"]:
                for c in C["c"]:
                    for sw in C["swing"]:
                        g = B.Gait(v=float(v), s=float(k * human_step(v, M.leg)), d=float(d), c=float(c), swing=sw, **kw)
                        r = B.evaluate(M, g, ("own",))
                        if not r["ok"] or r["range_over"]:
                            continue
                        for mode, key in (("core", "limit_core"), ("full", "limit")):
                            u = r[key]["own"]["use"]
                            if u <= 1.0 and (found[mode] is None or u < found[mode]["use"]):
                                found[mode] = {"v": float(v), "use": u, "joint": r[key]["own"]["joint"], "k": k, "d": d, "c": c, "swing": sw,
                                               "step_m": round(g.s, 4), "step_s": round(g.T, 3), "knee_mid": r["m"]["midstance_knee_deg"],
                                               "knee_max": r["m"]["knee_max_deg"]}
        for mode in ("core", "full"):
            if found[mode] is not None:
                best[mode] = found[mode]
        if found["core"] is None:
            miss += 1
            if miss >= 4:
                break
        else:
            miss = 0
    return name, fam, kw, best


def guero_check(M) -> dict:
    """OP2의 Dr. GUERO 걸음(편 무릎 뒤꿈치-앞꿈치, 걸음 0.6 s, 걸음 길이 0.10~0.13 m, 휘두르는 무릎 65~75°)을 발판 모서리로 구르는 기준 동작으로."""
    r = M.r
    out = []
    for step in r["known"]["guero_step_m"]:
        T = r["known"]["guero_step_s"]
        v = step / T
        best = None
        for c in (0.010, 0.020, 0.030, 0.040):
            for bhs, bto, tho in ((8, 15, 0.7), (8, 25, 0.7), (12, 25, 0.6), (5, 20, 0.8)):
                g = B.Gait(kind="roll", v=v, s=step, d=0.2, c=c, phi=8, beta_hs=bhs, beta_to=bto, t_ho=tho, load=0.1, pre=0.1, dip_mm=0.0,
                           x_heel=r["sole"][0], x_toe=r["sole"][1], r_heel=0.0, r_toe=0.0)
                e = B.evaluate(M, g, ("own",))
                if not e["ok"] or e["range_over"]:
                    continue
                row = {"v": round(v, 3), "step_m": step, "c": c, "beta_hs": bhs, "beta_to": bto, "core": e["limit_core"]["own"]["use"],
                       "core_joint": e["limit_core"]["own"]["joint"], "full": e["limit"]["own"]["use"], "full_joint": e["limit"]["own"]["joint"],
                       "knee_max": e["m"]["knee_max_deg"], "knee_mid": e["m"]["midstance_knee_deg"], "fall_ratio": e["m"]["fall_ratio"]}
                if best is None or row["core"] < best["core"]:
                    best = row
        out.append(best)
    return out


def run(jobs=10, log=print):
    C = walk.cfg()["calib"]
    fams = [("crouch", {"kind": "crouch", "knee": k}) for k in C["knee"]]
    tasks = [(name, fam, kw) for name in C["robots"] for fam, kw in fams]
    for name, r in C["robots"].items():                         # 편 무릎: 발판 모서리로 구르기(지금 발 그대로)
        for phi in (5, 10):
            for bhs, bto in ((8, 15), (8, 25)):
                tasks.append((name, "roll_edge", {"kind": "roll", "phi": phi, "beta_hs": bhs, "beta_to": bto, "t_ho": 0.7, "load": 0.1, "pre": 0.1,
                                                  "dip_mm": 0.0, "x_heel": r["sole"][0], "x_toe": r["sole"][1], "r_heel": 0.0, "r_toe": 0.0}))
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_ceil, tasks)
    out = {}
    for name in C["robots"]:
        M = GenericModel(C["robots"][name])
        row = {"leg_m": round(M.leg, 4), "mass_kg": round(M.mass, 3), "known": C["robots"][name]["known"], "ceil": {}}
        for fam in ("crouch", "roll_edge"):
            for mode in ("core", "full"):
                cands = [b[mode] for n, f, kw, b in res if n == name and f == fam and b[mode] is not None]
                row["ceil"][f"{fam}|{mode}"] = max(cands, key=lambda x: x["v"]) if cands else None
        if name == "op2":
            row["guero"] = guero_check(M)
        out[name] = row
        for k, v in row["ceil"].items():
            log(f"{name} {k}: " + ("없음" if v is None else f"{v['v']:.2f} m/s ({v['joint']}, 걸음 {v['step_m'] * 1000:.0f} mm·{v['step_s']} s, 발 여유 {v['c'] * 1000:.0f} mm, {v['swing']})"))
        log(f"   알려진 값: {row['known']}")
        for g in row.get("guero", []):
            log(f"   Dr. GUERO 걸음 {g}")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    log(f"→ {OUT}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("run",))
    ap.add_argument("--jobs", type=int, default=10)
    a = ap.parse_args()
    run(a.jobs)


if __name__ == "__main__":
    main()
