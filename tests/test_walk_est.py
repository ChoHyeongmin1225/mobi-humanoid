"""단계 4-1 포획점 입력 추정기(sim/walk/estimator.py): 실물에서 얻을 수 있는 신호(서보 관절 각 + IMU)만으로 낸 '포획점에서 두 발까지'가
시뮬 참값과 맞는다 — 서 있을 때, 지금 걸음(B0)으로 걸을 때(배운 정책 파일 없이 볼 수 있는 걸음), 발판 종류마다 접촉 후보 점."""
import json
import math

import mujoco
import numpy as np
import pytest

from cad import ROOT
from sim import walk
from sim.walk import rl_model, w2
from sim.walk.estimator import AccelSim, CapEstimator, imu_pos

OM = math.sqrt(9.81 / 0.205)


def _truth(m, d, root, soles, jac):
    """정책 입력의 정의 그대로(sim.walk.policy.Runner.obs): 무게중심 + 속도 ÷ ω에서 두 발바닥 자리까지, 몸이 보는 쪽 기준."""
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    mujoco.mj_jacSubtreeCom(m, d, jac, root)
    xi = d.subtree_com[root][:2] + (jac @ d.qvel)[:2] / OM
    Rb = d.xmat[root].reshape(3, 3)
    h = math.atan2(Rb[1, 0], Rb[0, 0])
    c, s = math.cos(h), math.sin(h)
    out = []
    for sd in ("l", "r"):
        v = xi - d.site_xpos[soles[sd]][:2]
        out += [c * v[0] + s * v[1], -s * v[0] + c * v[1]]
    return np.array(out)


def _walk_b0(vx, seconds, cfg=None, accel=True):
    """지금 걸음(B0)을 판정 모델에서 걸리며 20 ms마다 추정 값과 참값을 적는다 → (오차 배열(m), 넘어지지 않음). accel = 가속도계를 쓴다."""
    from sim.stage3 import servo as sv
    from sim.walk import zmp
    P = walk.robot_params()
    w0 = json.loads((ROOT / "docs" / "reports" / "walk_w0" / "summary.json").read_text(encoding="utf-8"))
    row = min((r for r in w0["sweep"]["rows"] if r.get("gp")), key=lambda r: abs(r["vx"] - vx))
    foot = w2.base_name()
    sv.MODEL_OVERRIDE[P.stage3.options[walk.cfg()["robot"]["option"]].variant] = w2.judge_xml(foot)
    rows, st = [], {}
    dt = 1.0 / float(P.stage3.policy_hz)

    def on_start(sim, _w):
        m = sim.m
        st.update(est=CapEstimator(foot, OM, dt, list(sim.joints), cfg), root=m.body("base_link").id, jac=np.zeros((3, m.nv)),
                  soles={s: m.site(f"{s}_foot__sole").id for s in ("l", "r")}, next=sim.d.time, chain=sim.on_step, acc=AccelSim(m, imu_pos(cfg), dt))

        def step(s_):
            if st["chain"] is not None:
                st["chain"](s_)
            if s_.d.time + 1e-9 >= st["next"]:
                st["next"] += dt
                roll, pitch, w = s_.imu()
                dv = st["acc"].step(s_.d, roll, pitch) if accel else None
                est = st["est"].update(s_.joint_angles(), roll, pitch, w, dv)
                rows.append(est - _truth(s_.m, s_.d, st["root"], st["soles"], st["jac"]))
        sim.on_step = step
    try:
        info, _lg = zmp.run(P, float(row["vx"]), row["gp"], seconds=seconds, on_start=on_start, every=1000, servo_set="sysid")
    finally:
        sv.MODEL_OVERRIDE.clear()
    return np.array(rows), bool(info.get("ok"))


def test_contact_candidates_follow_the_sole():
    """접촉 후보 점은 그 발 종류의 접촉 조각(cad.parts.leg.sole_pieces)에서 나온다: 설계 발판은 평평한 구간(−20~+29 mm)의 점이 가장 낮고,
    뒤꿈치·앞꿈치 호의 끝은 그보다 높다. 왼발·오른발은 거울상이다."""
    e = CapEstimator(w2.base_name(), OM, 0.02, [])
    L, R = e.pts["l"], e.pts["r"]
    assert len(L) == len(R) >= 12
    assert np.allclose(sorted(L[:, 0]), sorted(R[:, 0])) and np.allclose(sorted(L[:, 1]), sorted(-R[:, 1]), atol=1e-9)
    if rl_model.own_kind() == rl_model.PLATE:
        z0 = L[:, 2].min()
        flat = L[np.isclose(L[:, 2], z0)]
        assert flat[:, 0].min() == pytest.approx(-0.020, abs=1e-6) and flat[:, 0].max() == pytest.approx(0.029, abs=1e-6)
        assert L[L[:, 0] < -0.030][:, 2].min() > z0 + 0.003 and L[L[:, 0] > 0.045][:, 2].min() > z0 + 0.003


def test_estimator_matches_truth_when_standing_still():
    """몸을 기울여 놓고 가만히 있으면(관절 각만 바꾸지 않고 여러 번 부른다) 속도 몫은 0이고 자리 몫은 기구학 그대로다."""
    foot = w2.base_name()
    m = mujoco.MjModel.from_xml_path(str(w2.judge_xml(foot)))
    d = mujoco.MjData(m)
    names = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    e = CapEstimator(foot, OM, 0.02, names)
    q = np.zeros(len(names))
    for j, v in (("l_hip_pitch", -10.0), ("l_knee", 20.0), ("l_ankle_pitch", -11.0), ("r_hip_pitch", -10.0), ("r_knee", 20.0), ("r_ankle_pitch", -11.0)):
        q[names.index(j)] = math.radians(v)
    roll, pitch = math.radians(2.0), math.radians(-3.0)
    for _ in range(20):
        cap = e.update(q, roll, pitch, np.zeros(3))
    assert np.allclose(e.last["v"], 0.0, atol=1e-9)
    quat = np.zeros(4)
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    mujoco.mju_mat2Quat(quat, np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]]).reshape(-1))
    d.qpos[:3] = (1.0, -2.0, 0.4)                               # 몸이 어디에 있든 같다(발까지의 거리만 본다)
    d.qpos[3:7] = quat
    for j, v in zip(names, q):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = v
    truth = _truth(m, d, m.body("base_link").id, {s: m.site(f"{s}_foot__sole").id for s in ("l", "r")}, np.zeros((3, m.nv)))
    assert np.allclose(cap, truth, atol=1e-6)
    assert abs(cap[1] + cap[3]) < 0.02 and cap[1] < 0 < cap[3]              # 두 발 사이에 서 있다(왼발은 무게중심의 왼쪽)


def test_estimator_follows_the_baseline_walk():
    """지금 걸음(B0, 0.10 m/s)으로 걷는 동안 추정 값이 참값을 따른다: 앞뒤·옆 오차의 평균 3 mm 안, 표준편차는 앞뒤 2.5 mm · 옆 4 mm 안
    (학습 때 건 잡음 ±10 mm 안). 속도가 맞는지로 디딘 발을 가르지 않으면(높이만) 휘두르는 발이 새어 들어 앞뒤 평균이 뒤로 밀린다.
    가속도계를 빼고 다리 기구학만 고르면 흩어짐이 두 배 넘게 커진다(지금 걸음은 옆으로 20 mm쯤 뒤뚱거려 옆 속도가 빨리 바뀐다)."""
    err, ok = _walk_b0(0.10, 8.0)
    assert ok and len(err) > 300
    e = 1000.0 * err[100:]
    assert np.abs(e.mean(0)).max() < 3.0, e.mean(0)
    sd = e.std(0)
    assert max(sd[0], sd[2]) < 2.5 and max(sd[1], sd[3]) < 4.0, sd
    err0, ok0 = _walk_b0(0.10, 8.0, accel=False)
    sd0 = (1000.0 * err0[100:]).std(0)
    assert ok0 and sd0[0] > 2.0 * sd[0] and sd0[1] > 2.0 * sd[1], (sd, sd0)


def test_imu_position_follows_the_board_placement():
    """추정기가 아는 IMU 칩의 자리(params/walk.yaml estimator.imu_pos_mm)는 설계의 OpenCR 기판 자리(cad.bought) + 기판 위 칩 자리(imu_chip_mm)다.
    기판을 옮기면 이 값도 같이 고쳐야 한다 — 가속도계는 그 자리의 속도 변화를 잰다."""
    from cad import bought
    E = walk.cfg()["estimator"]
    row = bought.placement_row(bought.locations(walk.robot_params())["opencr"])
    chip = np.asarray(E["imu_chip_mm"], float)
    want = np.asarray(row["origin"], float) + chip[0] * np.asarray(row["x"], float) + chip[1] * np.asarray(row["y"], float) + chip[2] * np.asarray(row["z"], float)
    assert np.allclose(want, E["imu_pos_mm"], atol=0.1), (want, E["imu_pos_mm"])
    assert np.allclose(imu_pos() * 1000.0, E["imu_pos_mm"])
    # 기판 한가운데(공식 STEP의 기판 범위)
    oc = walk.robot_params().opencr
    assert chip[0] == pytest.approx(0.5 * (oc.board_x[0] + oc.board_x[1]), abs=0.05) and chip[1] == pytest.approx(0.5 * (oc.board_y[0] + oc.board_y[1]), abs=0.05)
