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


def test_design_body_collides_with_the_real_cad_shapes(monkeypatch):
    """설계 모델 'D'의 충돌 모양은 CAD 부품의 볼록 껍질이다(2026-12-10 사용자: "왜 실제 cad를 사용하지 않고…") — 서보만 상자.

    발바닥은 실제 윤곽(앞 타원 · 둥근 뒤꿈치)이다: 겉 상자보다 넓이가 작고, 앞-옆 대각선으로 디딜 수 있는 폭이 15% 넘게 좁다
    (예전에는 겉 상자라 실제보다 넓게 디뎠다 — 밀림 버티기가 좋게 나왔다).
    """
    from scipy.spatial import ConvexHull
    if not sk.CAD_JSON.exists():
        pytest.skip("software/sim/v2/model_cad.json 없음 — python -m cad.v2.sim_export")
    monkeypatch.delenv("V2_SHAPES", raising=False)
    lks = sk.links("D", Y)
    for l in lks:
        for b in l.boxes:
            if b.kind != "accent":
                assert (b.hull is None) == (b.kind == "servo"), (l.name, b.name, b.kind)
    xml, _ = sk.model_xml("D", Y)
    m = mujoco.MjModel.from_xml_string(xml)
    kinds = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g): int(m.geom_type[g]) for g in range(m.ngeom)}
    assert kinds["l_foot_plate"] == int(mujoco.mjtGeom.mjGEOM_MESH) and kinds["trunk_shell"] == int(mujoco.mjtGeom.mjGEOM_MESH)
    assert kinds["l_shin_knee_servo"] == int(mujoco.mjtGeom.mjGEOM_BOX)
    foot = next(b for l in lks if l.name == "l_foot" for b in l.boxes if b.name == "plate")
    sole = foot.hull[foot.hull[:, 2] < foot.hull[:, 2].min() + 1e-4][:, :2]              # 바닥에 닿는 면의 꼭짓점
    area = ConvexHull(sole).volume                                                      # 2D에서는 volume이 넓이
    box = 4.0 * foot.h[0] * foot.h[1]
    assert 0.85 * box < area < 0.95 * box, (area, box)
    way = np.array([math.cos(math.radians(40.0)), math.sin(math.radians(40.0))])        # 앞-옆 대각선
    reach = float(((sole - foot.c[:2]) @ way).max())
    assert reach < 0.85 * float(foot.h[:2] @ way), (reach, foot.h[:2] @ way)
    assert abs(float(((sole - foot.c[:2]) @ np.array([1.0, 0.0])).max()) - foot.h[0]) < 5e-4      # 발끝까지의 길이는 그대로
    monkeypatch.setenv("V2_SHAPES", "box")                                              # 견줄 때만: 예전처럼 겉 상자
    m2 = mujoco.MjModel.from_xml_string(sk.model_xml("D", Y)[0])
    assert all(int(t) == int(mujoco.mjtGeom.mjGEOM_BOX) for t in m2.geom_type)


def test_main_training_profile_uses_firmware_gains_and_a_friction_model():
    """본 학습(단계 E)의 조건 stage_e.yaml: 정책은 다리만(팔 · 목은 몸짓), 위치 제어의 세기는 실물 펌웨어의 P 값으로 낼 수 있는 값, 부하에 비례하는 마찰."""
    E = sk.sizing("e")
    assert E["profile"] == "e" and E["task"]["arms"] == "gesture"
    assert sk.sizing().get("task") is None                                              # 크기 정하기(단계 B)의 조건은 그대로
    duty_per_rad = 0.166 * 1.3217                                                       # Feetech 펌웨어: 오차 1 rad · P 1에 듀티 0.166, 맞춤 보정 1.3217
    assert abs(E["control"]["err_at_limit"] - 0.97 / (duty_per_rad * 5)) < 0.002        # 다리: P = 5
    assert abs(E["control"]["gesture_err_at_limit"] - 0.97 / (duty_per_rad * 16)) < 0.002   # 팔 · 목: P = 16
    if sk.CAD_JSON.exists():
        S = sk.servo_of("D", E)
        assert abs(S["torque_limit"] - S["kt"] * E["battery"]["volts"] / S["R"]) < 0.002   # 토크 상한 = 7.4 V 스톨(마찰은 물리에서 따로)
    F = E["servo_model"]["friction"]
    assert abs(F["load"] - (0.0685 + 0.1582)) < 1e-3 and 0.0 < E["servo_model"]["load_scale"][0] < 1.0 <= E["servo_model"]["load_scale"][1]
    for row in E["task"]["track_std"]:
        assert len(row) == 3
    assert E["task"]["track_std"][-1][1] < E["task"]["track_std"][0][1]                 # 속도 추종 보상의 폭은 좁아져 간다



def test_exported_policy_runs_with_numpy_only(tmp_path):
    """내보낸 정책을 numpy만으로 돌리는 계산(`sim.v2.policy_net` — 보드가 할 계산): 정규화 → 선형 · ELU → 선형, 관측 칸의 순서, 행동 → 서보 목표."""
    import json

    from sim.v2.policy_net import Policy
    rng = np.random.default_rng(3)
    joints = [f"j{i}" for i in range(20)]
    act_j, ges_j = joints[:6] + joints[9:15], joints[6:9] + joints[15:]
    n_obs = 3 + 3 + 20 + 20 + 12 + 3 + 8
    sizes = [n_obs, 32, 16, 12]
    arrs = {"mean": rng.normal(size=n_obs).astype(np.float32), "std": rng.uniform(0.1, 2.0, n_obs).astype(np.float32)}
    for i in range(3):
        arrs[f"W{i}"], arrs[f"b{i}"] = rng.normal(size=(sizes[i + 1], sizes[i])).astype(np.float32), rng.normal(size=sizes[i + 1]).astype(np.float32)
    default = rng.uniform(-0.5, 0.5, 20)
    spec = {"eps": 1e-2, "layers": 3, "obs": [["base_ang_vel", 3], ["projected_gravity", 3], ["joint_pos", 20], ["joint_vel", 20], ["actions", 12], ["command", 3], ["gesture", 8]],
            "joints": joints, "action_joints": act_j, "gesture_joints": ges_j, "default_pose": default.tolist(), "action_scale": 0.5, "policy_hz": 50}
    np.savez(tmp_path / "policy.npz", **arrs)
    (tmp_path / "policy.json").write_text(json.dumps(spec), encoding="utf-8")
    P = Policy(tmp_path)
    x = rng.normal(size=(5, n_obs))
    h = (x - arrs["mean"].astype(np.float64)) / (arrs["std"].astype(np.float64) + 1e-2)
    for i in range(3):
        h = h @ arrs[f"W{i}"].astype(np.float64).T + arrs[f"b{i}"]
        if i < 2:
            h = np.where(h > 0, h, np.expm1(np.minimum(h, 0)))
    assert np.abs(P.act(x) - h).max() < 1e-3 * max(1.0, float(np.abs(h).max()))
    gyro, grav, q, qd, cmd = rng.normal(size=3), np.array([0.0, 0.0, -1.0]), default + 0.1, rng.normal(size=20), np.array([0.2, 0.0, 0.1])
    o = P.observe(gyro, grav, q, qd, cmd)
    assert o.shape == (n_obs,) and np.allclose(o[6:26], 0.1, atol=1e-6) and np.allclose(o[46:58], 0.0) and np.allclose(o[-8:], 0.0)      # 몸짓이 없으면 서기 자세 = 0
    g = default[[joints.index(j) for j in ges_j]] + 0.3
    assert np.allclose(P.observe(gyro, grav, q, qd, cmd, g)[-8:], 0.3, atol=1e-6)
    t = P.step(gyro, grav, q, qd, cmd)
    assert np.allclose(t, default[[joints.index(j) for j in act_j]] + 0.5 * P.prev, atol=1e-6)                                        # 목표 = 서기 자세 + 배율 × 행동
    assert np.allclose(P.observe(gyro, grav, q, qd, cmd)[46:58], P.prev)                                                             # 다음 주기의 관측에는 직전 행동이 들어간다
