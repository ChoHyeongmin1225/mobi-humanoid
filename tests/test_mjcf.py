"""생성된 MJCF(sim/mjcf)와 정적 토크·범위 훑기 계산."""
import mujoco
import numpy as np
import pytest

from cad.assemblies import skeleton as sk
from cad.params import load
from sim.scripts import gen_mjcf, range_sweep, static_torque


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.mark.parametrize("placement", sk.PLACEMENTS)
def test_generated_file_is_untouched(P, placement):
    """sim/mjcf의 파일 = 지금 params로 새로 만든 것(손으로 고치지 않음, SPEC 10장)."""
    path = gen_mjcf.OUT / f"box_{placement}.xml"
    xml, _ = gen_mjcf.build_xml(P, placement)
    assert path.read_text(encoding="utf-8") == xml, "python -m sim.scripts.gen_mjcf 로 다시 만든다"


@pytest.mark.parametrize("placement", sk.PLACEMENTS)
def test_model_joints_mass_timestep(P, placement):
    m = mujoco.MjModel.from_xml_path(str(gen_mjcf.OUT / f"box_{placement}.xml"))
    hinges = {m.joint(i).name: i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE}
    assert set(hinges) == set(P.joints)
    for name, jid in hinges.items():
        axis = tuple(int(round(v)) for v in m.jnt_axis[jid])
        assert axis == tuple(1 if P.joints[name].axis == k else 0 for k in sk.XYZ), name
        assert np.degrees(m.jnt_range[jid]) == pytest.approx(P.joint_ranges[name]), name
    b = P.mass_budget_g
    total = (b.servos + b.head + b.battery + b.electronics_cables + b.other_prints) / 1000
    assert m.body_subtreemass[m.body("base_link").id] == pytest.approx(total, abs=0.001)   # 예산은 g 단위
    assert m.opt.timestep <= 0.002  # SPEC 10장: 물리 2 ms 이하


@pytest.mark.parametrize("placement", sk.PLACEMENTS)
def test_zero_pose_has_no_self_contact(P, placement):
    m = mujoco.MjModel.from_xml_path(str(gen_mjcf.OUT / f"box_{placement}.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    assert gen_mjcf.contact_pairs(m, d) == set()


@pytest.mark.parametrize("placement", sk.PLACEMENTS)
def test_static_torque_equilibrium(P, placement):
    res = static_torque.run(P, placement)
    assert set(res) == set(P.poses)
    for name, r in res.items():
        assert r["residual"] < 1e-6, name
        assert r["cop_inside"], name
        assert r["foot_tilt"] < 1e-3, name
    assert abs(res["stand"]["tau"]["r_knee"]) > 0
    assert abs(res["single_leg"]["tau"]["r_hip_roll"]) > abs(res["stand"]["tau"]["r_hip_roll"])


def test_sweep_covers_every_joint(P):
    rows, ctx = range_sweep.run(P, "backpack")
    joints = {r["joint"] for r in rows}
    assert joints == set(P.joints)
    for r in rows + ctx:
        if r["hit"] is not None:
            lo, hi = P.joint_ranges[r["joint"]]
            assert lo <= r["hit"] <= hi
