"""펌웨어 코어가 쓰는 생성 헤더(firmware/gen/*.h)를 설계 자료에서 뽑는다(단계 4-1).

    python -m sim.sil.gen                    # 모든 헤더를 다시 쓴다
    python -m sim.sil.gen policy out/rl/B5_plate_R3_s1_real    # 그 정책을 firmware/data/policy.{npz,json}으로 가져오고 헤더를 다시 쓴다

- model_data.h: 관절 표(이름·명령 범위 — 펌웨어 관절 순서 = 서보 ID − 1), 이름값 모델의 기구학·질량(추정기), 발바닥 접촉 후보 점, IMU 칩 자리, 추정기 값
- policy_data.h: 보행 정책의 가중치와 관측·행동 설명(firmware/data/policy.{npz,json} — 저장소에 넣어 둔 정책 파일)
- monitor_data.h: 자기 충돌 감시 모델(sim/collision/obb.yaml)의 링크 사슬·굵은 상자·고운 상자·감시 쌍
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

GEN = ROOT / "firmware" / "gen"
DATA = ROOT / "firmware" / "data"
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
    n_obs, hid, n_act = z["W0"].shape[1], z["W0"].shape[0], z["W3"].shape[0]
    assert z["W1"].shape == (hid, hid) and z["W2"].shape == (hid, hid) and z["W3"].shape == (n_act, hid) and n_obs == sum(o[1] for o in obs)
    out = [HEAD, "#pragma once\n#include <stdint.h>\n", f"// 정책: {spec['run']} ({spec['cond']} · {spec['foot']} · {spec['option']})\n",
           f"#define POL_NOBS {n_obs}\n#define POL_HID {hid}\n#define POL_NACT {n_act}\n#define POL_NPJ {len(spec['policy_joints'])}\n#define POL_NAJ {len(spec['action_joints'])}\n",
           f"#define POL_DT {ff(1.0 / spec['policy_hz'])}\n#define POL_ACTION_SCALE {ff(spec['action_scale'])}\n#define POL_DMAX {ff(float(spec['rate_limit']) / spec['policy_hz'])}"
           "          // 한 주기에 목표가 바뀌는 한도(rad)\n",
           f"#define POL_PERIOD_RANGE {ff(spec['period_range'])}\n#define POL_WZ_ARM {ff(spec['wz_arm'])}\n#define POL_STAND_CMD {ff(spec['stand_cmd'])}\n",
           f"#define POL_LEG_M {ff(spec['leg_m'])}\n#define POL_HUMAN_A {ff(spec['human']['a'])}\n#define POL_HUMAN_B {ff(spec['human']['b'])}\n",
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
    Y = yaml.safe_load((ROOT / "sim" / "collision" / "obb.yaml").read_text(encoding="utf-8"))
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


def import_policy(run) -> None:
    """학습한 정책(out/rl/<실행>)을 저장소의 firmware/data로 가져온다."""
    run = Path(run)
    DATA.mkdir(parents=True, exist_ok=True)
    for f in ("policy.npz", "policy.json"):
        shutil.copyfile(run / f, DATA / f)
    print("정책 가져옴:", run.name)


def headers() -> dict:
    return {"model_data.h": model_header(), "policy_data.h": policy_header(), "monitor_data.h": monitor_header(), "servo_data.h": servo_header()}


def write_all() -> None:
    GEN.mkdir(parents=True, exist_ok=True)
    for name, text in headers().items():
        (GEN / name).write_text(text, encoding="utf-8")
        print(f"{name}: {len(text) / 1000:.0f} kB")


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "policy":
        import_policy(sys.argv[2])
    write_all()
