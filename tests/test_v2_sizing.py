"""v2 크기 정하기(단계 B)의 뼈대 모델: 후보마다 모델이 만들어지고, 서보가 몸통 안에 들어 있고, 서기 자세가 풀린다."""
import math

import mujoco
import numpy as np
import pytest

from sim.v2 import skeleton as sk

Y = sk.sizing()
BODIES = tuple(Y["bodies"])


@pytest.mark.parametrize("name", BODIES)
def test_model_builds_with_twenty_joints(name):
    lks = sk.links(name, Y)
    js = sk.joints(lks)
    assert len(js) == 20 and len(set(js)) == 20
    for side in "lr":
        for j in sk.LEG + sk.ARM:
            assert f"{side}_{j}" in js
    assert {"neck_pan", "neck_tilt"} <= set(js)
    m = mujoco.MjModel.from_xml_string(sk.mjcf(lks))
    assert m.nq == 7 + 20 and m.nu == 0                      # 구동기는 학습 환경이 붙인다
    assert [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(1, m.njnt)] == list(js)


@pytest.mark.parametrize("name", BODIES)
def test_servos_battery_and_board_are_inside_the_trunk(name):
    """사용자 결정 5(2026-12-09): 서보(고관절 요 2 · 어깨 피치 2 · 목 팬 1)가 몸통 안으로 들어간다. 안에 든 것끼리 겹치지 않는다."""
    trunk = next(l for l in sk.links(name, Y) if l.name == "trunk")
    shell = next(b for b in trunk.boxes if b.kind == "shell")
    inner = [b for b in trunk.boxes if b.kind != "shell"]
    assert sorted(b.name for b in inner if b.kind == "servo") == ["l_hip_yaw_servo", "l_shoulder_servo", "neck_pan_servo", "r_hip_yaw_servo", "r_shoulder_servo"]
    eps = 1e-9
    for b in inner:
        assert np.all(b.c - b.h >= shell.c - shell.h - eps) and np.all(b.c + b.h <= shell.c + shell.h + eps), b.name
    for i, a in enumerate(inner):
        for b in inner[i + 1:]:
            gap = np.abs(a.c - b.c) - (a.h + b.h)
            assert gap.max() >= -eps, (a.name, b.name)


@pytest.mark.parametrize("name", BODIES)
def test_right_side_mirrors_the_left(name):
    by = {l.name: l for l in sk.links(name, Y)}
    for j in sk.LEG + sk.ARM:
        link = {"hip_yaw": "hip_yaw_link", "hip_roll": "hip_roll_link", "hip_pitch": "thigh", "knee": "shin", "ankle_pitch": "ankle_link",
                "ankle_roll": "foot", "shoulder_pitch": "shoulder", "shoulder_roll": "upper_arm", "elbow": "forearm"}[j]
        l, r = by[f"l_{link}"], by[f"r_{link}"]
        assert np.allclose(l.anchor * [1, -1, 1], r.anchor)
        want = (-l.range[1], -l.range[0]) if j in sk.MIRRORED else l.range
        assert np.allclose(want, r.range)


@pytest.mark.parametrize("name", BODIES)
def test_stand_pose_puts_the_mass_over_the_feet(name):
    lks = sk.links(name, Y)
    st = sk.stand(lks, Y)
    xml, _ = sk.model_xml(name, Y)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    feet = [d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"{s}_foot_site")] for s in "lr"]
    assert abs(feet[0][2] - feet[1][2]) < 1e-6 and abs(feet[0][2] - 0.002) < 1e-4       # 두 발바닥이 같은 높이(바닥에서 2 mm 띄워 놓음)
    assert abs(d.subtree_com[1][0] - np.mean([f[0] for f in feet])) < 1e-4            # 무게중심(x)이 발판 가운데 위
    assert abs(d.subtree_com[1][1]) < 1e-6
    assert math.isclose(st["mass"], float(m.body_subtreemass[1]), rel_tol=1e-9)
    for g in range(m.ngeom):                                                           # 서기 자세에서 바닥 아래로 내려간 형상이 없다
        low = (d.geom_xpos[g] - np.abs(d.geom_xmat[g].reshape(3, 3)) @ m.geom_size[g])[2]
        assert low > 0.0


def test_mass_budget_and_phone_share():
    rows = {n: sk.summary(n, Y) for n in BODIES}
    for n in ("S", "M", "L"):
        assert 1150 < rows[n]["mass_g"] < 1400                                         # 폰을 얹고 약 1.3 kg(v1 2.66 kg의 절반)
    phone = Y["common"]["head"]["phone_g"]
    assert math.isclose(rows["S"]["mass_g"] - rows["S0"]["mass_g"], phone, abs_tol=0.01)
    assert rows["S"]["one_leg_knee30"]["hip_roll"]["use"] < 0.6                        # 한 발 서기에서 고관절 롤이 서보 상한의 60% 아래


def test_reference_body_matches_the_measured_mass():
    if not sk.REF_JSON.exists():
        pytest.skip("out/v2/ref_microban.json 없음 — python -m sim.v2.ref_microban(vendor/reference/microban 필요)")
    r = sk.summary("ref", Y)
    assert abs(r["mass_g"] - 818.9) < 0.5 and r["servo"] == "XL330"


def test_design_body_from_cad_builds_and_stands():
    if not sk.CAD_JSON.exists():
        pytest.skip("software/sim/v2/model_cad.json 없음 — python -m cad.v2.sim_export")
    lks = sk.links("D", Y)
    assert len(sk.joints(lks)) == 20
    st = sk.stand(lks, Y)
    assert 1.05 < st["mass"] < 1.35 and 0.36 < st["height"] < 0.42
    xml, _ = sk.model_xml("D", Y)
    m = mujoco.MjModel.from_xml_string(xml)
    assert m.nq == 27
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(m.ngeom)]
    assert "l_foot_plate" in names and "r_foot_plate" in names                      # 발 마찰을 흔드는 대상
    assert sk.servo_of("D", Y)["torque_limit"] == Y["servos"]["HD1910_fit"]["torque_limit"]
