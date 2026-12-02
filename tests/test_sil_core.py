"""단계 4-1 펌웨어 코어(firmware/core — C++)의 계산을 파이썬 기준 구현과 대조한다: 정운동학·무게중심(MuJoCo), 포획점 추정기
(sim/walk/estimator.py), 정책 신경망과 그 앞뒤(sim/walk/policy_net.py·policy.py). 코어는 float(32비트)라 허용 오차를 둔다."""
import re
import json
import math

import mujoco
import numpy as np
import pytest

from cad import ROOT
from sim.sil import gen
from sim.sil.lib import Core
from sim.walk import w2
from sim.walk.estimator import CapEstimator, rot_rp
from sim.walk.policy import step_time
from sim.walk.policy_net import Policy

DATA = ROOT / "software" / "firmware" / "data"


@pytest.fixture(scope="module")
def core():
    return Core()


@pytest.fixture(scope="module")
def model():
    return gen.nominal_model()


def test_generated_headers_are_current():
    """생성 헤더는 설계 자료(params·모델·정책 파일)에서 다시 만든 것과 같다 — 설계를 바꾸면 `python -m sim.sil.gen`."""
    for name, text in gen.headers().items():
        assert (gen.GEN / name).read_text(encoding="utf-8") == text, f"software/firmware/gen/{name}이 낡았다 — python -m sim.sil.gen"


def test_joint_order_is_servo_id_order(core):
    from cad.docs51 import IDS
    assert core.nj == 20 and [IDS[j] for j in core.joints] == list(range(1, 21))


def test_kinematics_match_mujoco(core, model):
    """관절 각·각속도·몸통 기울기·각속도를 아무렇게나 주고 무게중심·그 속도·두 발바닥 기준점을 MuJoCo와 견준다(0.02 mm, 0.2 mm/s 안)."""
    m = model
    d = mujoco.MjData(m)
    names = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    od = core.order(names)
    qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in names])
    vadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in names])
    root = m.body("base_link").id
    jac = np.zeros((3, m.nv))
    rng = np.random.default_rng(1)
    for _ in range(40):
        q = np.array([rng.uniform(*m.jnt_range[m.joint(j).id]) for j in names])
        qd = rng.uniform(-3.0, 3.0, len(names))
        roll, pitch = rng.uniform(-0.4, 0.4, 2)
        gyro = rng.uniform(-2.0, 2.0, 3)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, rot_rp(roll, pitch).reshape(-1))
        d.qpos[:3] = 0.0
        d.qpos[3:7] = quat
        d.qpos[qadr] = q
        d.qvel[:] = 0.0
        d.qvel[3:6] = gyro
        d.qvel[vadr] = qd
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_jacSubtreeCom(m, d, jac, root)
        k = core.kin(q[od], qd[od], roll, pitch, gyro)
        assert np.allclose(k["com"], d.subtree_com[root], atol=2e-5)
        assert np.allclose(k["vcom"], jac @ d.qvel, atol=2e-4)
        assert np.allclose(k["sole_l"], d.site_xpos[m.site("l_foot__sole").id], atol=2e-5)
        assert np.allclose(k["sole_r"], d.site_xpos[m.site("r_foot__sole").id], atol=2e-5)


def _walkish(names, n, rng):
    """걸음 비슷한 관절 각·기울기·각속도·가속도계 값의 줄(추정기 대조용 — 두 발이 번갈아 낮아지고 몸이 흔들린다)."""
    base = {"hip_pitch": -0.35, "knee": 0.7, "ankle_pitch": -0.37}
    rows = []
    for k in range(n):
        ph = 2 * math.pi * k / 30.0
        q = np.zeros(len(names))
        for i, j in enumerate(names):
            tail = j[2:] if j[:2] in ("l_", "r_") else j
            sgn = 1.0 if j.startswith("l_") else -1.0
            if tail in base:
                q[i] = base[tail] + 0.25 * sgn * math.sin(ph + (0.6 if tail == "knee" else 0.0)) * (1.0 if tail != "knee" else 0.8)
            elif tail == "hip_roll":
                q[i] = 0.06 * math.sin(ph)
            elif tail == "ankle_roll":
                q[i] = -0.06 * math.sin(ph)
            elif tail == "shoulder_pitch":
                q[i] = -0.3 * sgn * math.sin(ph)
        q += rng.normal(0.0, 0.003, len(names))
        rows.append((q, 0.05 * math.sin(ph), 0.04 + 0.03 * math.cos(2 * ph), rng.normal(0.0, 0.3, 3), rng.normal(0.0, 0.01, 2)))
    return rows


@pytest.mark.parametrize("accel", [True, False])
def test_estimator_matches_python_reference(core, model, accel):
    """같은 입력 줄을 파이썬 추정기와 펌웨어 추정기에 넣는다: 포획점 4칸이 0.05 mm 안, 디딘 발 가중이 0.002 안."""
    m = model
    names = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    od = core.order(names)
    om = math.sqrt(9.81 / float(json.loads((DATA / "policy.json").read_text(encoding="utf-8"))["com_h"]))
    ref = CapEstimator(w2.base_name(), om, 0.02, names)
    core.est_reset(0.02)
    rng = np.random.default_rng(3)
    worst = 0.0
    for q, roll, pitch, gyro, dv in _walkish(names, 240, rng):
        a = ref.update(q, roll, pitch, gyro, dv if accel else None)
        b, diag = core.est_update(q[od], roll, pitch, gyro, dv if accel else None)
        worst = max(worst, float(np.abs(a - b).max()))
        assert abs(diag[0] - ref.last["w_left"]) < 2e-3
    assert worst < 5e-5, worst


def test_policy_network_matches_numpy(core):
    pol = Policy(DATA)
    rng = np.random.default_rng(5)
    n_act = pol.layers[-1][0].shape[0]
    for _ in range(50):
        obs = pol.mean + rng.normal(0.0, 1.5, len(pol.mean)) * (pol.std + 0.01)
        assert np.allclose(core.policy_act(obs, n_act), pol.act(obs), atol=2e-4)
    for v in (0.0, 0.05, 0.1, 0.2, 0.35, 0.45, 0.8):
        assert core.step_time(v) == pytest.approx(step_time(v, pol.spec["leg_m"], pol.spec["human"]), abs=1e-5)


def test_walk_controller_matches_runner_logic(core):
    """정책 앞뒤(관측 만들기 → 행동 → 목표: 변화율 제한·명령 범위 → 걸음 위상)가 sim.walk.policy.Runner.step과 같다 — 같은 입력 줄을 넣어 견준다."""
    from sim import walk
    pol = Policy(DATA)
    sp = pol.spec
    J = core.joints
    P = walk.robot_params()
    lo = np.array([math.radians(P.joint_ranges[j][0]) for j in J])
    hi = np.array([math.radians(P.joint_ranges[j][1]) for j in J])
    default = np.array([sp["default_pose"][j] for j in J])
    pj = [J.index(j) for j in sp["policy_joints"]]
    aj = [J.index(j) for j in sp["action_joints"]]
    nj = len(aj)
    dmax = float(sp["rate_limit"]) / sp["policy_hz"]
    a1 = np.zeros(nj + 1)
    a2 = np.zeros(nj + 1)
    goal = default[aj].copy()
    phase = 0.0
    stop_left = 0.0
    core.walk_reset()
    rng = np.random.default_rng(7)
    q = default.copy()
    for k in range(150):
        cmd = np.array([0.0, 0.0, 0.0]) if (k < 20 or 70 <= k < 85 or k >= 140) else np.array([0.30, 0.0, 0.4 if k > 100 else 0.0])
        gyro, grav = rng.normal(0, 0.3, 3), np.array([0.05, -0.02, -1.0])
        qd, cap = rng.normal(0, 1.0, 20), rng.normal(0, 0.03, 4)
        q = q + rng.normal(0, 0.01, 20)
        p = 2 * math.pi * phase
        obs = np.concatenate([gyro, grav, (q - default)[pj], 0.1 * qd[pj], a1, a2, cmd, [math.sin(p), math.cos(p)], 10.0 * cap])
        act = pol.act(obs)
        want = default[aj] + sp["action_scale"] * act[:nj]
        want = np.clip(np.clip(want, goal - dmax, goal + dmax), lo[aj], hi[aj])
        goal = want
        tgt = default.copy()
        tgt[aj] = want
        a2, a1 = a1, act
        gs = float(np.linalg.norm(cmd[:2])) + float(sp["wz_arm"]) * abs(float(cmd[2]))
        stepping = gs > float(sp["stand_cmd"])
        if float(sp.get("stop_s", 0.0)) > 0:                    # 멈춤 걸음
            stop_left = float(sp["stop_s"]) if stepping else max(0.0, stop_left - 1.0 / sp["policy_hz"])
            stepping = stepping or stop_left > 0
        if stepping:
            T = step_time(gs, sp["leg_m"], sp["human"]) * (1.0 + float(sp["period_range"]) * math.tanh(float(act[nj])))
            phase = (phase + (1.0 / sp["policy_hz"]) / (2.0 * T)) % 1.0
        w, t = core.walk_step(cmd, gyro, grav, q, qd, cap, nj)
        ph, _T, o = core.walk_state(len(obs))
        assert np.allclose(o, obs, atol=1e-5)
        assert np.allclose(w, want, atol=3e-4) and np.allclose(t, tgt, atol=3e-4)
        assert abs(ph - phase) < 2e-4 or abs(abs(ph - phase) - 1.0) < 2e-4


def test_monitor_matches_python_reference(core):
    """자기 충돌 감시: 펌웨어 코드와 파이썬 기준(sim/collision/monitor.py)이 같은 답을 낸다 — 통과·범위 밖·막는 쌍 번호(가장 앞의 것).
    자세는 범위 안 아무 데나, 서기 자세 둘레, 두 발을 붙이는 쪽 세 가지로 뽑는다(절반 넘게 막히는 자세다)."""
    from sim.collision.monitor import FastMonitor, Monitor
    mon = FastMonitor()
    J = core.joints
    lo = np.array([mon.ranges[j][0] for j in J])
    hi = np.array([mon.ranges[j][1] for j in J])
    sp = json.loads((DATA / "policy.json").read_text(encoding="utf-8"))
    default = np.degrees([sp["default_pose"][j] for j in J])
    rng = np.random.default_rng(11)
    blocked = 0
    for k in range(450):
        if k % 3 == 0:
            q = rng.uniform(lo, hi)
        elif k % 3 == 1:
            q = np.clip(default + rng.normal(0, 12.0, len(J)), lo, hi)
        else:
            q = default + rng.normal(0, 4.0, len(J))
            for s_ in ("l", "r"):
                q[J.index(f"{s_}_hip_roll")] += (-1 if s_ == "l" else 1) * rng.uniform(0, 12)
            q = np.clip(q, lo, hi)
        a = mon.check_fast(dict(zip(J, q)))
        b, _tests = core.monitor_check(np.radians(q))
        assert b == (-1 if not a else a[0]), (k, a[:3], b)
        blocked += bool(a)
    assert 150 < blocked < 400
    ref = Monitor()                                           # 느린 기준 구현으로도 몇 개
    for _ in range(4):
        q = np.clip(default + rng.normal(0, 10.0, len(J)), lo, hi)
        a = ref.check(dict(zip(J, q)))
        assert core.monitor_check(np.radians(q))[0] == (-1 if not a else a[0])
    q = default.copy()
    q[J.index("l_knee")] = hi[J.index("l_knee")] + 1.0
    assert core.monitor_check(np.radians(q))[0] == -2          # 범위 밖


def test_ble_name_and_moved_values_come_from_params():
    """BLE 광고 이름의 프로젝트명 = params project.name(사용자 2026-11-25 'Mobi'). 넘어짐 반사의 나머지 값과 끄기 동작은 params safety에서 헤더로 간다(v0.19)."""
    import yaml

    from cad.params import load
    from sim.sil import gen
    P = load()
    Y = yaml.safe_load((gen.ROOT / "software/protocol/ble.yaml").read_text(encoding="utf-8"))
    assert Y["gatt"]["name_prefix"] == str(P.project.name) == "Mobi"
    head = (gen.ROOT / "software/firmware/gen/config_data.h").read_text(encoding="utf-8")
    proto = (gen.ROOT / "software/firmware/gen/proto_gen.h").read_text(encoding="utf-8")
    assert '#define BLE_NAME_PREFIX "Mobi"' in proto
    li, ar, sm = P.safety.fall.lift_inhibit, P.safety.fall.after_reflex, P.safety.shutdown_motion
    val = lambda name: float(re.search(rf"#define {name} ([-0-9.e]+)f?\b", head).group(1))
    assert val("CFG_FALL_RATE_MIN") == pytest.approx(float(li.rate_min_rad_s)) and val("CFG_LIFT_UPRIGHT_S") == pytest.approx(float(li.upright_s))
    assert val("CFG_RELAX_REST_RATE") == pytest.approx(float(ar.rest_rad_s)) and val("CFG_RELAX_REST_S") == pytest.approx(float(ar.rest_s))
    assert f"#define SHUT_N {len(sm['keys'])}" in head and f"#define SHUT_INHIBIT_FROM {int(sm.inhibit_from)}" in head
    assert f"#define CFG_RELAX_MAX_US {int(round(float(ar.max_s) * 1e6))}u" in head and f"#define CFG_RELAX_MIN_US {int(round(float(ar.min_s) * 1e6))}u" in head
    C = yaml.safe_load((gen.ROOT / "software/firmware/config.yaml").read_text(encoding="utf-8"))
    assert "fall" not in C and "shutdown" not in C                      # 옮긴 값이 두 곳에 있지 않다
