"""펌웨어 코어가 쓰는 생성 헤더(firmware/gen/*.h)를 설계 자료에서 뽑는다(단계 4-1).

    python -m sim.sil.gen                    # 모든 헤더를 다시 쓴다
    python -m sim.sil.gen policy out/rl/B5_plate_R3_s1_real    # 그 정책을 firmware/data/policy.{npz,json}으로 가져오고 헤더를 다시 쓴다

- model_data.h: 관절 표(이름·명령 범위 — 펌웨어 관절 순서 = 서보 ID − 1), 이름값 모델의 기구학·질량(추정기), 발바닥 접촉 후보 점, IMU 칩 자리, 추정기 값
- policy_data.h: 보행 정책의 가중치와 관측·행동 설명(firmware/data/policy.{npz,json} — 저장소에 넣어 둔 정책 파일)
- monitor_data.h: 자기 충돌 감시 모델(sim/collision/obb.yaml)의 링크 사슬·굵은 상자·고운 상자·감시 쌍
- gesture_data.h: 몸짓의 자세 열쇠(params gestures — 단계 4-3). 열쇠마다 무게중심 앞뒤 자리가 서기와 같게 하는 발목 보정을 이름값 모델로 풀어 같이 적는다
헤더는 저장소에 넣는다(아두이노 IDE만으로 펌웨어를 빌드할 수 있게). tests/test_sil_gen.py가 다시 만들어 대조한다.
"""
from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

from cad import ROOT

GEN = ROOT / "software" / "firmware" / "gen"
DATA = ROOT / "software" / "firmware" / "data"
HEAD = "// 생성 파일 — 손으로 고치지 않는다. `python -m sim.sil.gen`이 다시 만든다(tests/test_sil_gen.py가 대조).\n"


def ff(x) -> str:
    """float32 값의 C 글자(끝에 f)."""
    s = f"{float(np.float32(x)):.9g}"
    if not any(c in s for c in ".en"):
        s += ".0"
    return s + "f"


def arr(name: str, values, ctype="float", per_line=8, dims: str | None = None) -> str:
    v = np.asarray(values)
    flat = v.reshape(-1)
    items = [ff(x) if ctype == "float" else str(int(x)) for x in flat]
    lines = [", ".join(items[i:i + per_line]) for i in range(0, len(items), per_line)]
    d = dims if dims is not None else "".join(f"[{n}]" for n in v.shape)
    return f"static const {ctype} {name}{d} = {{\n  " + ",\n  ".join(lines) + "\n};\n"


def joint_order() -> list:
    """펌웨어 관절 순서(서보 ID 1~20 → 색인 0~19)."""
    from cad.docs51 import IDS
    names = [j for j, _sid in sorted(IDS.items(), key=lambda kv: kv[1])]
    assert [IDS[j] for j in names] == list(range(1, len(names) + 1))
    return names


def nominal_model():
    """추정기가 쓰는 이름값 모델(설계 발판의 판정 모델)."""
    import mujoco
    from sim.walk import w2
    return mujoco.MjModel.from_xml_path(str(w2.judge_xml(w2.base_name())))


def imu_mount(P=None) -> np.ndarray:
    """기판(STEP) 좌표 → 몸통 좌표 회전(3×3): 열 = 기판 x·y·z 축이 몸통에서 가리키는 방향."""
    from cad import bought
    from sim import walk
    row = bought.placement_row(bought.locations(P or walk.robot_params())["opencr"])
    return np.stack([np.asarray(row[k], float) for k in ("x", "y", "z")], axis=1)


def model_header(P=None) -> str:
    import mujoco
    from sim import walk
    from sim.walk import w2
    from sim.walk.estimator import CapEstimator, imu_pos
    P = P or walk.robot_params()
    J = joint_order()
    m = nominal_model()
    spec = json.loads((DATA / "policy.json").read_text(encoding="utf-8"))
    om = math.sqrt(9.81 / float(spec["com_h"]))
    bodies = [b for b in range(1, m.nbody)]                  # 0 = world를 뺀다. 몸통이 0번
    idx = {b: i for i, b in enumerate(bodies)}
    parent, joint, pos, axis, mass, com = [], [], [], [], [], []
    for b in bodies:
        js = [j for j in range(m.njnt) if m.jnt_bodyid[j] == b]
        assert np.allclose(m.body_quat[b], [1, 0, 0, 0]), f"{m.body(b).name}: 링크 좌표가 돌아가 있다"
        if b == bodies[0]:
            assert m.body(b).name == "base_link" and len(js) == 1 and m.jnt_type[js[0]] == mujoco.mjtJoint.mjJNT_FREE
            parent.append(-1); joint.append(-1); pos.append([0.0, 0.0, 0.0]); axis.append([0.0, 0.0, 1.0])
        else:
            assert len(js) == 1 and m.jnt_type[js[0]] == mujoco.mjtJoint.mjJNT_HINGE and np.allclose(m.jnt_pos[js[0]], 0.0), m.body(b).name
            assert idx[int(m.body_parentid[b])] < idx[b]
            parent.append(idx[int(m.body_parentid[b])]); joint.append(J.index(m.joint(js[0]).name))
            pos.append(m.body_pos[b].tolist()); axis.append(m.jnt_axis[js[0]].tolist())
        mass.append(float(m.body_mass[b])); com.append(m.body_ipos[b].tolist())
    assert sorted(j for j in joint if j >= 0) == list(range(len(J)))
    est = CapEstimator(w2.base_name(), om, 0.02, [])
    pts = np.stack([est.pts["l"], est.pts["r"]])
    E = walk.cfg()["estimator"]
    out = [HEAD, "#pragma once\n#include <stdint.h>\n",
           f"#define FW_NJ {len(J)}                 // 관절(서보) 수. 관절 색인 = 서보 ID − 1\n",
           "static const char* const JOINT_NAME[FW_NJ] = {\n  " + ", ".join(f'"{j}"' for j in J) + "\n};\n",
           "// 명령 범위(rad) — params joint_ranges. 펌웨어가 목표를 이 범위로 자른다\n",
           arr("JOINT_LO", [math.radians(P.joint_ranges[j][0]) for j in J], dims="[FW_NJ]"),
           arr("JOINT_HI", [math.radians(P.joint_ranges[j][1]) for j in J], dims="[FW_NJ]"),
           f"\n// 이름값 모델의 기구학·질량(링크 0 = 몸통 base_link, 부모가 먼저). 모든 관절은 링크 원점을 지나는 축 하나\n#define KIN_NB {len(bodies)}\n",
           "// 링크 이름: " + ", ".join(m.body(b).name for b in bodies) + "\n",
           arr("KIN_PARENT", parent, "int8_t", 21, "[KIN_NB]"), arr("KIN_JOINT", joint, "int8_t", 21, "[KIN_NB]"),
           arr("KIN_POS", pos, per_line=3, dims="[KIN_NB][3]"), arr("KIN_AXIS", axis, per_line=3, dims="[KIN_NB][3]"),
           arr("KIN_MASS", mass, dims="[KIN_NB]"), arr("KIN_COM", com, per_line=3, dims="[KIN_NB][3]"),
           f"#define KIN_TOTAL_MASS {ff(sum(mass))}\n",
           "\n// 포획점 입력 추정기(sim/walk/estimator.py) — 값은 params/walk.yaml estimator, 접촉 후보 점은 발판 윤곽(cad.parts.leg.sole_pieces)\n",
           f"#define EST_OMEGA {ff(om)}               // 포획점의 ω = sqrt(g ÷ 무게중심 높이 {spec['com_h']} m) — 정책이 배운 값\n",
           f"#define EST_STANCE_SIGMA {ff(float(E['stance_sigma_mm']) / 1000.0)}\n#define EST_STANCE_SIGMA_V {ff(E['stance_sigma_v'])}\n#define EST_VEL_TAU {ff(E['vel_tau_s'])}\n",
           arr("EST_IMU_POS", imu_pos(), dims="[3]"),
           "// IMU 장착: 기판(STEP) 좌표의 벡터를 몸통 좌표로 돌리는 행렬(행 우선) — 설계의 OpenCR 자리(cad.bought). 칩 축이 기판 축과 같은지는 단계 5에서 확인\n",
           arr("IMU_MOUNT", imu_mount(P), per_line=3, dims="[9]"),
           arr("EST_FOOT_BODY", [idx[m.body(f"{s}_foot").id] for s in ("l", "r")], "int8_t", 2, "[2]"),
           arr("EST_SOLE_SITE", [m.site_pos[m.site(f"{s}_foot__sole").id] for s in ("l", "r")], per_line=3, dims="[2][3]"),
           f"#define EST_NPTS {pts.shape[1]}\n", arr("EST_SOLE_PTS", pts, per_line=3, dims="[2][EST_NPTS][3]")]
    return "".join(out)


def policy_header() -> str:
    """firmware/data/policy.{npz,json} → 가중치와 설명."""
    from sim import walk
    spec = json.loads((DATA / "policy.json").read_text(encoding="utf-8"))
    z = np.load(DATA / "policy.npz")
    J = joint_order()
    obs = spec["obs"]
    want = [["gyro", 3, 1.0], ["gravity", 3, 1.0], ["joint_pos", len(spec["policy_joints"]), 1.0], ["joint_vel", len(spec["policy_joints"]), 0.1],
            ["action", len(spec["action_joints"]) + 1, 1.0], ["action_prev", len(spec["action_joints"]) + 1, 1.0], ["command", 3, 1.0], ["phase", 2, 1.0], ["capture", 4, 10.0]]
    assert obs == want, "관측 구성이 firmware/core/policy.cpp가 아는 것과 다르다"
    assert spec["activation"] == "elu" and spec["layers"] == 4 and not spec.get("ref")
    c = walk.cfg()["rl"]["command"]
    cmdr = {"vx": [float(c["stages"][-1]["vx"][0]), float(c["stages"][-1]["vx"][1])], "vy": float(c["vy"][1]), "wz": float(c["stages"][-1]["wz"])}
    n_obs, hid, n_act = z["W0"].shape[1], z["W0"].shape[0], z["W3"].shape[0]
    assert z["W1"].shape == (hid, hid) and z["W2"].shape == (hid, hid) and z["W3"].shape == (n_act, hid) and n_obs == sum(o[1] for o in obs)
    out = [HEAD, "#pragma once\n#include <stdint.h>\n", f"// 정책: {spec['run']} ({spec['cond']} · {spec['foot']} · {spec['option']})\n",
           f"#define POL_NOBS {n_obs}\n#define POL_HID {hid}\n#define POL_NACT {n_act}\n#define POL_NPJ {len(spec['policy_joints'])}\n#define POL_NAJ {len(spec['action_joints'])}\n",
           f"#define POL_DT {ff(1.0 / spec['policy_hz'])}\n#define POL_ACTION_SCALE {ff(spec['action_scale'])}\n#define POL_DMAX {ff(float(spec['rate_limit']) / spec['policy_hz'])}"
           "          // 한 주기에 목표가 바뀌는 한도(rad)\n",
           f"#define POL_PERIOD_RANGE {ff(spec['period_range'])}\n#define POL_WZ_ARM {ff(spec['wz_arm'])}\n#define POL_STAND_CMD {ff(spec['stand_cmd'])}\n"
           f"#define POL_STOP_S {ff(spec.get('stop_s', 0.0))}              // 멈춤 걸음: 서기 명령 뒤에도 걸음 박자를 이어 가는 시간(s)\n",
           f"#define POL_LEG_M {ff(spec['leg_m'])}\n#define POL_HUMAN_A {ff(spec['human']['a'])}\n#define POL_HUMAN_B {ff(spec['human']['b'])}\n",
           f"// 배운 명령 범위(params/walk.yaml rl.command 마지막 단계) — 펌웨어가 WALK 명령을 이 범위로 자른다\n"
           f"#define POL_VX_MIN {ff(cmdr['vx'][0])}\n#define POL_VX_MAX {ff(cmdr['vx'][1])}\n#define POL_VY_MAX {ff(cmdr['vy'])}\n#define POL_WZ_MAX {ff(cmdr['wz'])}\n",
           arr("POL_PJ", [J.index(j) for j in spec["policy_joints"]], "int8_t", 20, "[POL_NPJ]"),
           arr("POL_AJ", [J.index(j) for j in spec["action_joints"]], "int8_t", 20, "[POL_NAJ]"),
           arr("POL_DEFAULT", [spec["default_pose"][j] for j in J], dims="[FW_NJ]"),
           arr("POL_MEAN", z["mean"], dims="[POL_NOBS]"), arr("POL_INV_STD", 1.0 / (z["std"].astype(np.float64) + float(spec["eps"])), dims="[POL_NOBS]")]
    for i in range(4):
        out.append(arr(f"POL_W{i}", z[f"W{i}"], dims=f"[{z[f'W{i}'].size}]"))
        out.append(arr(f"POL_B{i}", z[f"b{i}"], dims=f"[{z[f'b{i}'].size}]"))
    return "".join(out)


def monitor_header() -> str:
    """sim/collision/obb.yaml(자기 충돌 감시 모델) → 표. 판정은 sim/collision/monitor.py Monitor.check와 같게 firmware/core/monitor.cpp가 한다."""
    import yaml
    from sim.collision import obb as ob
    Y = yaml.safe_load((ROOT / "software" / "sim" / "collision" / "obb.yaml").read_text(encoding="utf-8"))
    J = joint_order()
    chain = Y["chain"]
    li = {c["link"]: i for i, c in enumerate(chain)}
    assert chain[0]["parent"] is None and all(li[c["parent"]] < i for i, c in enumerate(chain) if c["parent"] is not None)
    rots = [(-1, 0.0)]                                        # 고운 상자의 회전 종류(링크 좌표의 한 축 둘레) — 0번 = 안 돌림
    obbs, el_and, el_un, box_el = [], [], [], [0]

    def add(rows):
        start = len(obbs)
        for r in rows:
            key = (int(r[6]), float(r[7])) if int(r[6]) >= 0 else (-1, 0.0)
            if key not in rots:
                rots.append(key)
            obbs.append((r[:3], r[3:6], rots.index(key)))
        return start, len(obbs)

    for b in Y["boxes"]:
        for e in b["fine"]:
            a_ = add(e["and"])
            u_ = add(e["union"]) if "union" in e else a_
            el_and.append(a_)
            el_un.append(u_)
        box_el.append(len(el_and))
    R = [np.eye(3) if ax < 0 else ob._rot(int(ax), float(dg)) for ax, dg in rots]
    assert len(Y["boxes"]) < 256 and len(rots) < 256 and len(obbs) < 65536
    out = [HEAD, "#pragma once\n#include <stdint.h>\n",
           f"// 자기 충돌 감시 모델 — {Y['source']['mjcf']} (sha256 {Y['source']['sha256'][:12]}…, params {Y['source']['params_version']}). 단위 mm\n",
           f"#define MON_NLINK {len(chain)}\n#define MON_NBOX {len(Y['boxes'])}\n#define MON_NPAIR {len(Y['pairs'])}\n#define MON_NEL {len(el_and)}\n#define MON_NOBB {len(obbs)}\n#define MON_NROT {len(rots)}\n",
           "// 링크 사슬(부모가 먼저): 부모 번호, 관절(펌웨어 관절 색인, 없으면 −1), 부모 좌표에서의 원점, 관절 축, 관절 범위(deg)\n",
           arr("MON_LINK_PARENT", [-1 if c["parent"] is None else li[c["parent"]] for c in chain], "int8_t", 21, "[MON_NLINK]"),
           arr("MON_LINK_JOINT", [J.index(c["joint"]) if c["joint"] else -1 for c in chain], "int8_t", 21, "[MON_NLINK]"),
           arr("MON_LINK_ORIGIN", [c.get("origin_mm", [0, 0, 0]) for c in chain], per_line=3, dims="[MON_NLINK][3]"),
           arr("MON_LINK_AXIS", [c.get("axis") or [0, 0, 1] for c in chain], per_line=3, dims="[MON_NLINK][3]"),
           arr("MON_RANGE_LO", [c["range_deg"][0] if c["joint"] else 0.0 for c in chain], dims="[MON_NLINK]"),
           arr("MON_RANGE_HI", [c["range_deg"][1] if c["joint"] else 0.0 for c in chain], dims="[MON_NLINK]"),
           "// 굵은 상자(링크 축과 나란): 링크, 가운데, 반 길이, 고운 요소의 범위 [MON_BOX_EL[i], MON_BOX_EL[i + 1])\n",
           arr("MON_BOX_LINK", [li[b["link"]] for b in Y["boxes"]], "uint8_t", 24, "[MON_NBOX]"),
           arr("MON_BOX_C", [b["c"] for b in Y["boxes"]], per_line=3, dims="[MON_NBOX][3]"),
           arr("MON_BOX_H", [b["h"] for b in Y["boxes"]], per_line=3, dims="[MON_NBOX][3]"),
           arr("MON_BOX_EL", box_el, "uint16_t", 24, "[MON_NBOX + 1]"),
           "// 고운 요소: and 상자들의 범위와 union 상자들의 범위(고운 상자 표의 [시작, 끝))\n",
           arr("MON_EL_AND", el_and, "uint16_t", 12, "[MON_NEL][2]"), arr("MON_EL_UN", el_un, "uint16_t", 12, "[MON_NEL][2]"),
           "// 고운 상자: 가운데, 반 길이, 회전 종류\n",
           arr("MON_OBB_C", [o[0] for o in obbs], per_line=3, dims="[MON_NOBB][3]"), arr("MON_OBB_H", [o[1] for o in obbs], per_line=3, dims="[MON_NOBB][3]"),
           arr("MON_OBB_ROT", [o[2] for o in obbs], "uint8_t", 32, "[MON_NOBB]"),
           arr("MON_ROT", [r.reshape(-1) for r in R], per_line=9, dims="[MON_NROT][9]"),
           "// 감시 쌍: 굵은 상자 둘과 여유(mm)\n",
           arr("MON_PAIR_A", [p_[0] for p_ in Y["pairs"]], "uint8_t", 32, "[MON_NPAIR]"), arr("MON_PAIR_B", [p_[1] for p_ in Y["pairs"]], "uint8_t", 32, "[MON_NPAIR]"),
           arr("MON_PAIR_MARGIN", [p_[2] for p_ in Y["pairs"]], per_line=16, dims="[MON_NPAIR]")]
    return "".join(out)


MODEL_NUMBER = {"XL430-W250-T": 1060, "XC430-W240-T": 1080, "XM430-W350-T": 1020}       # ROBOTIS e-manual 제어 표의 Model Number(0)


def servo_table(P=None) -> list:
    """서보마다의 설정 — 조립 설명서 2장의 표(cad.docs51.servo_rows)와 같은 원본. 서보 설정 스크립트(bench/servo_config.py)와 펌웨어가 같이 쓴다."""
    from cad.docs51 import servo_rows
    from sim import walk
    P = P or walk.robot_params()
    rows = []
    for r in servo_rows(P):
        cur = int(P.actuation.hip_roll_current_limit.register) if r["mode"] == 5 else 0
        rows.append({"id": r["id"], "joint": r["joint"], "model_name": r["model"], "model": MODEL_NUMBER[r["model"]], "reverse": int(bool(r["reverse"])),
                     "op_mode": int(r["mode"]), "min_pos": int(r["min"]), "max_pos": int(r["max"]), "pwm_limit": 885, "current_limit": cur})
    assert [r["id"] for r in rows] == list(range(1, len(rows) + 1)) and [r["joint"] for r in rows] == joint_order()
    return rows


SERVO_COMMON = {"baud_code": 4, "baud_bps": 2_000_000, "return_delay": 10, "temp_limit": 72, "pos_d": 4000, "pos_i": 0, "pos_p": 640}   # 설명서 2장 '공통'(SPEC 3장)


def servo_header() -> str:
    rows = servo_table()
    c = SERVO_COMMON
    out = [HEAD, "#pragma once\n#include <stdint.h>\n",
           "// 서보 설정 표(조립 설명서 2장과 같은 원본 — cad.docs51.servo_rows). 방향이 반대인 서보는 Drive Mode 0번 비트를 켜 두므로\n"
           "// 위치 값은 모든 관절이 2048 + 관절 각 ÷ 0.088°다(스스로 정한 것 124).\n",
           "struct ServoRow {\n  uint8_t id;\n  uint16_t model;         // Model Number(0): 1060 XL430-W250, 1080 XC430-W240, 1020 XM430-W350\n"
           "  uint8_t reverse;        // Drive Mode(10) 0번 비트\n  uint8_t op_mode;        // Operating Mode(11): 3 위치, 5 전류 기반 위치\n"
           "  int32_t min_pos, max_pos;   // Min/Max Position Limit(52/48)\n  uint16_t pwm_limit;     // PWM Limit(36)\n"
           "  uint16_t current_limit; // Current Limit(38) — 0이면 그 항목이 없는 서보\n};\n",
           f"#define SERVO_BAUD {c['baud_bps']}u\n#define SERVO_BAUD_CODE {c['baud_code']}\n#define SERVO_RETURN_DELAY {c['return_delay']}\n#define SERVO_TEMP_LIMIT {c['temp_limit']}\n"
           f"#define SERVO_POS_D {c['pos_d']}\n#define SERVO_POS_I {c['pos_i']}\n#define SERVO_POS_P {c['pos_p']}\n",
           "static const ServoRow SERVO_TABLE[] = {\n"]
    for r in rows:
        out.append(f"  {{{r['id']}, {r['model']}, {r['reverse']}, {r['op_mode']}, {r['min_pos']}, {r['max_pos']}, {r['pwm_limit']}, {r['current_limit']}}},   // {r['joint']} ({r['model_name']})\n")
    out.append("};\n")
    return "".join(out)


def stand_constants(P=None) -> dict:
    """서기 제어(sim/stage3/scenarios.py stand — 3.3·3.4 게이트의 것)가 쓰는 값: 서기 자세, 계획 무게중심을 1 m 옮길 때의 관절 각 변화(역운동학 기울기),
    이름값 로봇이 서 있을 때의 관절 하중(목표 − 엔코더), 발목 피치 서보의 위치 이득, 무게. 게이트와 같은 모델·전압으로 낸다."""
    from cad.params import load
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.servo import Sim
    P = P or load()
    opt = g31.resolve(P, "R3")
    kw = {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"]}
    sim = Sim(opt["variant"], P, None, **kw)
    st = sc.stand_pose(P)
    sim.set_pose(st)
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    J = sim.joints
    c0 = w.origin + w.c_off
    o0, _ = w.ik_pose(c0, w.feet0)
    o1, _ = w.ik_pose(c0 + np.array([0.001, 0.0]), w.feet0)
    ff = sc._nominal_hold(P, opt["variant"], kw, st, w.kp_n)
    return {"pose": {j: float(st.get(j, 0.0)) for j in J}, "dqx": {j: float((o1.get(j, 0.0) - o0.get(j, 0.0)) / 0.001) for j in J},
            "ff": {j: float(ff[i]) for i, j in enumerate(J)}, "kp": {j: float(w.kp_n[i]) for i, j in enumerate(J)}, "mg": float(w.cx.mg)}


def config_header() -> str:
    """firmware/config.yaml + params(safety — 넘어짐 반사·끄기 동작 포함, neck.gaze, stage3.gait·com_x_est) + 서기 제어 값 → config_data.h."""
    import yaml
    from cad.params import load
    P = load()
    C = yaml.safe_load((ROOT / "software" / "firmware" / "config.yaml").read_text(encoding="utf-8"))
    J = joint_order()
    S = stand_constants(P)
    spec = json.loads((DATA / "policy.json").read_text(encoding="utf-8"))
    rad = math.radians
    stand = [rad(S["pose"][j]) for j in J]
    assert np.allclose(stand, [spec["default_pose"][j] for j in J], atol=1e-6), "서기 자세와 정책의 기본 자세가 다르다 — 걷기와 서기 사이를 그대로 넘나들 수 없다"
    sp = P.safety.shutdown_pose
    sit = dict(S["pose"])
    for sd in ("l", "r"):
        sit.update({f"{sd}_hip_pitch": float(sp.hip_pitch), f"{sd}_knee": float(sp.knee), f"{sd}_ankle_pitch": float(sp.ankle_pitch),
                    f"{sd}_shoulder_roll": float(sp.shoulder_roll) * (1 if sd == "l" else -1)})
    sf = P.safety.fall
    assert str(sf.center_rule) == "pan_sign" and str(sf.speed) == "servo_max"
    deep = P.stage21_poses.sit_deep
    li, ar, sm = sf.lift_inhibit, sf.after_reflex, P.safety.shutdown_motion
    assert str(ar.mode) == "hold_present" and int(round(float(li.rate_hold_s) * C["cycle_hz"])) <= 64
    keys = [list(k) for k in sm["keys"]]
    k0, k1 = keys[0], keys[1]
    assert (k0[0], k0[1], k0[2]) == (float(sp.hip_pitch), float(sp.knee), float(sp.ankle_pitch)), "끄기 동작의 첫 열쇠는 앉은 자세(params safety.shutdown_pose)에서 팔·고개만"
    assert (k1[0], k1[1], k1[2]) == (float(deep.l_hip_pitch), float(deep.l_knee), float(deep.l_ankle_pitch)), "둘째 열쇠는 깊이 앉기(params stage21_poses.sit_deep)"
    shut = []
    for row in keys:
        h, kn, an, shp, tilt, T, fb = row[:7]
        roll_out = float(row[7]) if len(row) > 7 else None      # 어깨 롤(바깥 +) — 적지 않으면 서기 자세의 값
        elbow_in = float(row[8]) if len(row) > 8 else 0.0       # 팔꿈치(안쪽 +)
        q = dict(S["pose"])
        for sd in ("l", "r"):
            sg = 1.0 if sd == "l" else -1.0
            q.update({f"{sd}_hip_pitch": float(h), f"{sd}_knee": float(kn), f"{sd}_ankle_pitch": float(an), f"{sd}_shoulder_pitch": float(shp), f"{sd}_elbow": -sg * elbow_in})
            if roll_out is not None:
                q[f"{sd}_shoulder_roll"] = sg * roll_out
        q["neck_tilt"] = float(tilt)
        shut.append(([rad(q[j]) for j in J], float(T), bool(fb)))
    rule = {"current_side": 1, "up_side": 2}
    rf = [dict(sf.reflex[k]) for k in ("front", "back", "side")]
    g, cx, gz = P.stage3.gait, P.stage3.com_x_est, P.neck.gaze
    us = lambda sec: f"{int(round(float(sec) * 1e6))}u"
    out = [HEAD, "#pragma once\n#include <stdint.h>\n",
           "// 주기·시간(firmware/config.yaml)\n",
           f"#define CFG_CYCLE_US {us(1.0 / C['cycle_hz'])}\n#define CFG_POLICY_DIV {int(C['policy_div'])}\n#define CFG_STATE_DIV {int(C['state_div'])}\n#define CFG_HEALTH_DIV {int(C['health_div'])}\n",
           f"#define CFG_HEARTBEAT_TIMEOUT_US {us(C['heartbeat_timeout_s'])}\n#define CFG_WALK_TIMEOUT_US {us(C['walk_timeout_s'])}\n",
           f"#define CFG_BATT_WARN_MV {int(round(C['battery']['warn_v'] * 1000))}\n#define CFG_BATT_CUT_MV {int(round(C['battery']['cut_v'] * 1000))}\n#define CFG_BATT_HOLD_US {us(C['battery']['hold_s'])}\n",
           f"#define CFG_TEMP_LIMIT_C {int(C['temp']['limit_c'])}\n#define CFG_TEMP_CLEAR_C {int(C['temp']['clear_c'])}\n",
           f"#define CFG_BUTTON_IGNORE_US {us(C['button']['ignore_boot_s'])}\n#define CFG_OFF_RETRY_US {us(C['button']['off_retry_s'])}\n",
           f"#define CFG_IMU_ATT_TAU {ff(C['imu']['att_tau_s'])}\n#define CFG_IMU_ACCEL_GATE {ff(C['imu']['accel_gate'])}\n",
           f"#define CFG_SIT_S {ff(C['motion']['sit_s'])}\n#define CFG_RISE_S {ff(C['motion']['rise_s'])}\n#define CFG_WALK_TO_STAND_S {ff(C['motion']['walk_to_stand_s'])}\n"
           f"#define CFG_STOP_SPEED {ff(C['motion']['stop_speed'])}\n#define CFG_WALK_SETTLE_S {ff(C['motion']['walk_settle_s'])}\n#define CFG_MON_EVENT_GAP_US {us(C['monitor']['event_gap_s'])}\n",
           "// 넘어짐 반사의 나머지 값(params safety.fall.lift_inhibit·after_reflex — 단계 4-1에서 정함)\n",
           f"#define CFG_FALL_RATE_MIN {ff(li.rate_min_rad_s)}\n#define CFG_FALL_RATE_N {int(round(float(li.rate_hold_s) * C['cycle_hz']))}\n"
           f"#define CFG_LIFT_UPRIGHT_COS {ff(math.cos(rad(float(li.upright_deg))))}\n#define CFG_LIFT_UPRIGHT_S {ff(li.upright_s)}\n"
           f"#define CFG_FALL_LEAN_MIN {ff(rad(float(li.lean_gesture_deg)))}          // 몸짓으로 몸통을 이만큼 넘게 숙이고 있으면 각속도 조건 없이 건다\n"
           f"#define CFG_RELAX_REST_RATE {ff(ar.rest_rad_s)}\n#define CFG_RELAX_REST_S {ff(ar.rest_s)}\n"
           f"#define CFG_RELAX_MIN_US {us(ar.min_s)}\n#define CFG_RELAX_MAX_US {us(ar.max_s)}\n",
           f"#define PIN_POWER_OFF {int(C['pins']['power_off'])}\n#define PIN_BUTTON_SENSE {int(C['pins']['button_sense'])}\n#define PIN_PHONE_SWITCH {int(C['pins']['phone_switch'])}\n",
           "\n// 관절 색인(서보 ID − 1)\n", "".join(f"#define J_{j.upper()} {i}\n" for i, j in enumerate(J)),
           "\n// 넘어짐(params safety.fall): 몸통이 판정 각을 넘으면 정책 정지·몸 관절 Goal PWM, 목 반사는 그보다 먼저. 반사 자세는 앞·뒤·옆 순서\n",
           f"#define CFG_FALL_DETECT_COS {ff(math.cos(rad(float(sf.detect_deg))))}     // cos {float(sf.detect_deg):g}°\n"
           f"#define CFG_FALL_REFLEX_COS {ff(math.cos(rad(float(sf.neck_reflex_tilt))))}     // cos {float(sf.neck_reflex_tilt):g}°\n"
           f"#define CFG_FALL_BODY_PWM {int(sf.body_pwm)}\n#define CFG_PWM_FULL {int(P.actuators.pwm_full)}\n#define CFG_FALL_CENTER {ff(rad(float(sf.center_deg)))}\n"
           f"#define CFG_PAN_LIMIT {ff(rad(float(P.joint_ranges.neck_pan[1])))}\n",
           "// 팬 규칙: 0 = 적힌 값, 1 = 지금 돌린 쪽 끝(정면 근처면 잰 팬의 부호 쪽, 0이면 왼쪽), 2 = 위로 가는 옆\n",
           arr("REFLEX_PAN_RULE", [rule.get(r["neck_pan"], 0) if isinstance(r["neck_pan"], str) else 0 for r in rf], "uint8_t", 3, "[3]"),
           arr("REFLEX_PAN", [0.0 if isinstance(r["neck_pan"], str) else rad(float(r["neck_pan"])) for r in rf], dims="[3]"),
           arr("REFLEX_TILT", [rad(float(r["neck_tilt"])) for r in rf], dims="[3]"),
           f"\n// 시선(params neck.gaze): 사다리꼴 속도 한계\n#define CFG_GAZE_V {ff(rad(float(gz.v_max_dps)))}\n#define CFG_GAZE_A {ff(rad(float(gz.a_max_dps2)))}\n",
           "\n// 자세(rad): 서기(= 정책의 기본 자세), 앉기(= 끄기 자세 params safety.shutdown_pose)\n",
           arr("POSE_STAND", stand, dims="[20]"), arr("POSE_SIT", [rad(sit[j]) for j in J], dims="[20]"),
           "\n// 끄기 동작의 자세 열쇠(params safety.shutdown_motion): 앉은 자세 다음에 차례로\n",
           f"#define SHUT_N {len(shut)}\n#define SHUT_INHIBIT_FROM {int(sm.inhibit_from)}\n#define CFG_SHUT_SETTLE_S {ff(sm.settle_s)}\n"
           f"#define CFG_SHUT_FB_MAX {ff(rad(float(sm.get('feedback_max_deg', 0.0))))}          // 끄기 동작 동안 IMU 발목 보정의 한도(rad, 0 = 없음)\n",
           arr("SHUT_Q", [q for q, _t, _f in shut], dims="[SHUT_N][20]"), arr("SHUT_T", [t for _q, t, _f in shut], dims="[SHUT_N]"),
           arr("SHUT_FB", [int(f) for _q, _t, f in shut], "uint8_t", 16, "[SHUT_N]"),
           "\n// 서기 제어(sim/stage3/scenarios.py): IMU 발목 보정 이득, 앞뒤 무게중심 추정(params stage3.com_x_est)\n",
           f"#define CFG_IMU_KP {ff(g.imu_kp)}\n#define CFG_IMU_KD {ff(g.imu_kd)}\n#define CFG_IMU_HIP_KD {ff(g.get('imu_hip_kd', 0.0))}\n",
           f"#define CFG_CX_ENABLED {int(bool(cx.enabled))}\n#define CFG_CX_KI {ff(cx.ki)}\n#define CFG_CX_TAU {ff(cx.tau_f)}\n#define CFG_CX_MAX {ff(float(cx.max_mm) / 1000)}\n"
           f"#define CFG_CX_TARGET {ff(float(cx.get('target_mm', 0.0)) / 1000)}\n#define CFG_CX_EVENT_S {ff(cx.get('limit_event_s', 3.0))}\n#define CFG_CX_MG {ff(S['mg'])}\n",
           f"#define CFG_CX_KP {ff(S['kp']['l_ankle_pitch'])}              // 발목 피치 서보의 위치 이득(N·m/rad) — 하중 = 이득 × (목표 − 엔코더)\n",
           "// 계획 무게중심을 앞으로 1 m 옮길 때의 관절 각 변화(rad/m), 이름값 로봇이 서 있을 때의 발목 피치 하중(목표 − 엔코더, rad: 왼·오른)\n",
           arr("CX_DQX", [rad(S["dqx"][j]) for j in J], dims="[20]"),
           arr("CX_FF", [rad(S["ff"]["l_ankle_pitch"]), rad(S["ff"]["r_ankle_pitch"])], dims="[2]")]
    assert S["kp"]["l_ankle_pitch"] == S["kp"]["r_ankle_pitch"]
    return "".join(out)


GEST_VALUES = ("r_shoulder_pitch", "r_shoulder_roll", "r_elbow", "l_shoulder_pitch", "l_shoulder_roll", "l_elbow", "neck_pan", "neck_tilt", "lean", "ankle_both", "ankle_one")
GEST_FLAG = {"right": 1, "left": 2, "legs": 4, "neck": 8}


def _com_fn(P):
    """(관절 각 deg 사전 → 발 좌표에서 본 전신 무게중심 x(m), 서기 자세 deg). 발바닥은 평평하게 놓인다(몸통 피치 = −(고관절 + 무릎 + 발목))."""
    import mujoco
    from sim.stage3 import scenarios as sc
    m = nominal_model()
    d = mujoco.MjData(m)
    stand = {j: 0.0 for j in joint_order()}
    stand.update(sc.stand_pose(P))
    adr = {j: int(m.jnt_qposadr[m.joint(j).id]) for j in stand}
    base, feet = m.body("base_link").id, [m.body(f"{s}_foot").id for s in ("l", "r")]

    def com_x(q: dict) -> float:
        d.qpos[:] = m.qpos0
        for j, v in q.items():
            d.qpos[adr[j]] = math.radians(v)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        c = d.subtree_com[base]
        return float(np.mean([(d.xmat[f].reshape(3, 3).T @ (c - d.xpos[f]))[0] for f in feet]))
    return com_x, stand


def gesture_spec(P=None) -> dict:
    """params gestures → 몸짓마다 자세 열쇠 표. 열쇠 한 줄 = GEST_VALUES 순서의 값(deg): 오른팔 셋·왼팔 셋(관절 각 그대로), 시선에 더하는 팬·틸트, 몸통 숙임,
    그리고 무게중심의 앞뒤 자리를 서기와 같게 하는 발목 각 변화(두 팔 다 쓸 때 · 한 팔만 쓸 때) — 고관절은 −(숙임 + 발목 변화)만큼 간다.
    → {"moves": {이름: {"id", "flags", "t": [...], "keys": [[...]]}}, "base": 서기 자세의 값 줄, "speed": [최소, 최대], "abort_s"}"""
    from cad.params import load
    P = P or load()
    G = P.gestures
    ids = {k: int(v["id"]) for k, v in proto_spec()["gestures"].items()}
    assert set(ids) == set(G.moves), f"protocol/gestures.yaml과 params gestures.moves의 이름이 다르다: {sorted(set(ids) ^ set(G.moves))}"
    com_x, stand = _com_fn(P)
    c0 = com_x(stand)
    arm_base = {s: [stand[f"{s}_shoulder_pitch"], stand[f"{s}_shoulder_roll"], stand[f"{s}_elbow"]] for s in ("l", "r")}

    def joints(a, side):          # [피치, 롤(바깥 +), 팔꿈치(안쪽 +)] → 그 팔의 관절 각
        sg = 1.0 if side == "l" else -1.0
        return [float(a[0]), sg * float(a[1]), -sg * float(a[2])]

    def balance(r, l, tilt, lean):
        """발목 각 변화 δ: 고관절 −(lean + δ), 발목 +δ일 때 무게중심 x가 서기와 같다(이분법)."""
        if not bool(G.balance):
            return 0.0
        q = dict(stand)
        q.update({"r_shoulder_pitch": r[0], "r_shoulder_roll": r[1], "r_elbow": r[2], "l_shoulder_pitch": l[0], "l_shoulder_roll": l[1], "l_elbow": l[2],
                  "neck_tilt": stand["neck_tilt"] + tilt})
        lo, hi = -20.0, 40.0
        for _ in range(48):
            mid = 0.5 * (lo + hi)
            for s in ("l", "r"):
                q[f"{s}_hip_pitch"] = stand[f"{s}_hip_pitch"] - lean - mid
                q[f"{s}_ankle_pitch"] = stand[f"{s}_ankle_pitch"] + mid
            if com_x(q) > c0:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    moves = {}
    for name in sorted(ids, key=ids.get):
        rows, ts, flags = [], [], 0
        keys = [dict(k) for k in G.moves[name]["keys"]]
        assert keys and not (set(keys[-1]) - {"t"}), f"{name}: 마지막 열쇠는 서기 자세(t만)여야 한다"
        body = any(set(k) & {"arm", "r_arm", "l_arm", "lean"} for k in keys)      # 팔이나 몸통을 쓰는 몸짓 — 고개만 쓰는 몸짓은 균형 보정을 하지 않는다(걷는 중에도 받는다)
        for k in keys:
            assert not (set(k) - {"t", "arm", "r_arm", "l_arm", "neck", "lean"}), f"{name}: 모르는 칸 {sorted(k)}"
            r = joints(k["r_arm"] if "r_arm" in k else k["arm"], "r") if ("r_arm" in k or "arm" in k) else list(arm_base["r"])
            l = joints(k["l_arm"] if "l_arm" in k else k["arm"], "l") if ("l_arm" in k or "arm" in k) else list(arm_base["l"])
            neck = [float(x) for x in k.get("neck", [0.0, 0.0])]
            lean = float(k.get("lean", 0.0))
            flags |= (GEST_FLAG["right"] if ("r_arm" in k or "arm" in k) else 0) | (GEST_FLAG["left"] if ("l_arm" in k or "arm" in k) else 0)
            flags |= (GEST_FLAG["neck"] if any(neck) else 0) | (GEST_FLAG["legs"] if lean else 0)
            both = balance(r, l, neck[1], lean) if body else 0.0
            one = balance(r, arm_base["l"], neck[1], lean) if body else 0.0
            rows.append(r + l + neck + [lean, both, one])
            ts.append(float(k["t"]))
        if body:
            flags |= GEST_FLAG["legs"]                         # 팔을 쓰면 균형 보정으로 다리도 쓴다
        moves[name] = {"id": ids[name], "flags": flags, "t": ts, "keys": rows}
    lo, hi = (int(v) for v in G.speed_pct)
    assert 0 < lo <= 100 <= hi <= 255
    return {"moves": moves, "base": arm_base["r"] + arm_base["l"] + [0.0] * 5, "speed": [lo, hi], "abort_s": float(G.abort_s), "stand": stand}


def gesture_header() -> str:
    S = gesture_spec()
    rad = math.radians
    names = list(S["moves"])
    first, n = [], 0
    for nm in names:
        first.append(n)
        n += len(S["moves"][nm]["t"])
    out = [HEAD, "#pragma once\n#include <stdint.h>\n",
           "// 몸짓의 자세 열쇠(params gestures, 번호는 protocol/gestures.yaml) — 서기 자세에서 시작해 열쇠를 차례로 코사인으로 잇고 서기 자세로 끝난다.\n"
           "// 열쇠 한 줄(rad): 오른팔 셋(어깨 피치·롤·팔꿈치 — 관절 각 그대로), 왼팔 셋, 시선에 더하는 팬·틸트, 몸통 숙임,\n"
           "// 무게중심의 앞뒤 자리를 서기와 같게 하는 발목 각 변화(두 팔 다 쓸 때 · 한 팔만 쓸 때). 고관절은 −(숙임 + 발목 변화)만큼 간다.\n"
           "// side 1은 오른팔만(왼팔은 서기 자세), side 2는 그것을 좌우로 뒤집어 왼팔이 한다.\n",
           f"#define GEST_N {len(names)}\n#define GEST_NKEY {n}\n#define GEST_NV {len(GEST_VALUES)}\n",
           f"#define GEST_SPEED_MIN {S['speed'][0]}\n#define GEST_SPEED_MAX {S['speed'][1]}\n#define GEST_ABORT_S {ff(S['abort_s'])}\n",
           "".join(f"#define GEST_FLAG_{k.upper()} {v}\n" for k, v in GEST_FLAG.items()),
           "// 값 줄의 자리\n#define GV_ARM_R 0\n#define GV_ARM_L 3\n#define GV_PAN 6\n#define GV_TILT 7\n#define GV_LEAN 8\n#define GV_ANKLE_BOTH 9\n#define GV_ANKLE_ONE 10\n",
           "struct GestMove {\n  uint8_t id;        // GESTURE id\n  uint8_t flags;     // GEST_FLAG_*: 오른팔·왼팔·다리(숙임·균형 보정)·목\n  uint16_t first;    // 첫 열쇠의 줄 번호\n  uint16_t n;        // 열쇠 수\n};\n",
           "static const GestMove GEST_MOVE[GEST_N] = {\n"]
    for nm, f0 in zip(names, first):
        mv = S["moves"][nm]
        out.append(f"  {{{mv['id']}, {mv['flags']}, {f0}, {len(mv['t'])}}},   // {nm}\n")
    out.append("};\n")
    out.append(arr("GEST_T", [x for nm in names for x in S["moves"][nm]["t"]], dims="[GEST_NKEY]"))
    out.append(arr("GEST_KEY", [[rad(v) for v in row] for nm in names for row in S["moves"][nm]["keys"]], per_line=len(GEST_VALUES), dims="[GEST_NKEY][GEST_NV]"))
    out.append("// 서기 자세의 값 줄(몸짓의 처음과 끝)\n" + arr("GEST_BASE", [rad(v) for v in S["base"]], per_line=len(GEST_VALUES), dims="[GEST_NV]"))
    return "".join(out)


def proto_spec() -> dict:
    import yaml
    Y = yaml.safe_load((ROOT / "software" / "protocol" / "ble.yaml").read_text(encoding="utf-8"))
    G = yaml.safe_load((ROOT / "software" / "protocol" / "gestures.yaml").read_text(encoding="utf-8"))["gestures"]
    size = {"u8": 1, "i8": 1, "u16": 2, "i16": 2}
    msgs = {}
    for name, (typ, direction, fields) in Y["messages"].items():
        fl = []
        for f in fields:
            n, t = f.split(":")
            cnt = 1
            if "x" in t:
                t, cnt = t.split("x")
            fl.append((n, t, int(cnt)))
        msgs[name] = {"type": int(typ), "dir": direction, "fields": fl, "size": sum(size[t] * c for _n, t, c in fl)}
    import zlib
    ghash = zlib.crc32(json.dumps({k: v["id"] for k, v in sorted(G.items())}, sort_keys=True).encode()) & 0xFFFF
    return {"Y": Y, "gestures": G, "messages": msgs, "gesture_hash": ghash}


def proto_header() -> str:
    S = proto_spec()
    Y = S["Y"]
    out = [HEAD, "#pragma once\n#include <stdint.h>\n", "// 폰 ↔ 보드 프로토콜(protocol/ble.yaml·gestures.yaml)\n",
           f"#define PROTO_VERSION {int(Y['version'])}\n#define PROTO_UART_BAUD {int(Y['uart']['baud'])}u\n#define PROTO_SYNC0 0x{int(Y['uart']['sync'][0]):02X}\n"
           f"#define PROTO_SYNC1 0x{int(Y['uart']['sync'][1]):02X}\n#define PROTO_MAX_FRAME {int(Y['uart']['max_frame'])}\n#define PROTO_GESTURE_HASH 0x{S['gesture_hash']:04X}\n"]
    for name, m in S["messages"].items():
        out.append(f"#define MSG_{name} 0x{m['type']:02X}\n#define MSG_{name}_SIZE {m['size']}\n")
    out += [f"#define MODE_{k} {v}\n" for k, v in Y["modes"].items()]
    out += [f"#define FLAG_{k} (1u << {v})\n" for k, v in Y["flags"].items()]
    out += [f"#define EVENT_{k} {v}\n" for k, v in Y["events"].items()]
    out += [f"#define GESTURE_{k.upper()} {v['id']}\n" for k, v in S["gestures"].items()]
    out += [f"#define GESTURE_RESULT_{k} {int(v)}\n" for k, v in Y["gesture_results"].items()]
    for k in ("service", "cmd", "state", "event", "info"):
        out.append(f'#define BLE_UUID_{k.upper()} "{Y["gatt"][k]}"\n')
    out.append(f"#define BLE_MTU {int(Y['gatt']['mtu'])}\n#define BLE_NAME_PREFIX \"{Y['gatt']['name_prefix']}\"\n")
    return "".join(out)


def kotlin_constants() -> str:
    S = proto_spec()
    Y = S["Y"]
    L = ["// 생성 파일 — 손으로 고치지 않는다. `python -m sim.sil.gen`이 protocol/ble.yaml·gestures.yaml에서 만든다.", "package gen", "",
         "object BleProtocol {", f"    const val VERSION = {int(Y['version'])}", f"    const val MTU = {int(Y['gatt']['mtu'])}", f"    const val NAME_PREFIX = \"{Y['gatt']['name_prefix']}\"",
         f"    const val GESTURE_HASH = 0x{S['gesture_hash']:04X}"]
    L += [f'    const val UUID_{k.upper()} = "{Y["gatt"][k]}"' for k in ("service", "cmd", "state", "event", "info")]
    for name, m in S["messages"].items():
        L += [f"    const val MSG_{name} = 0x{m['type']:02X}", f"    const val MSG_{name}_SIZE = {m['size']}"]
    L += [f"    const val MODE_{k} = {v}" for k, v in Y["modes"].items()]
    L += [f"    const val FLAG_{k} = 1 shl {v}" for k, v in Y["flags"].items()]
    L += [f"    const val EVENT_{k} = {v}" for k, v in Y["events"].items()]
    L += [f"    const val GESTURE_{k.upper()} = {v['id']}" for k, v in S["gestures"].items()]
    L += [f"    const val GESTURE_RESULT_{k} = {int(v)}        // EVENT GESTURE_DONE arg의 윗바이트" for k, v in Y["gesture_results"].items()]
    from cad.params import load
    lo, hi = (int(v) for v in load().gestures.speed_pct)
    L += [f"    const val GESTURE_SPEED_MIN = {lo}        // GESTURE speed(%) — 보드가 이 범위로 자른다(0 = 100)", f"    const val GESTURE_SPEED_MAX = {hi}"]
    return "\n".join(L + ["}", ""])


def import_policy(run) -> None:
    """학습한 정책(out/rl/<실행>)을 저장소의 firmware/data로 가져온다."""
    run = Path(run)
    DATA.mkdir(parents=True, exist_ok=True)
    for f in ("policy.npz", "policy.json"):
        shutil.copyfile(run / f, DATA / f)
    print("정책 가져옴:", run.name)


def headers() -> dict:
    return {"model_data.h": model_header(), "policy_data.h": policy_header(), "monitor_data.h": monitor_header(), "servo_data.h": servo_header(),
            "config_data.h": config_header(), "proto_gen.h": proto_header(), "gesture_data.h": gesture_header()}


def write_all() -> None:
    GEN.mkdir(parents=True, exist_ok=True)
    for name, text in headers().items():
        (GEN / name).write_text(text, encoding="utf-8")
        print(f"{name}: {len(text) / 1000:.0f} kB")
    kt = ROOT / "software" / "app" / "gen" / "BleProtocol.kt"
    kt.parent.mkdir(parents=True, exist_ok=True)
    kt.write_text(kotlin_constants(), encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "policy":
        import_policy(sys.argv[2])
    write_all()
