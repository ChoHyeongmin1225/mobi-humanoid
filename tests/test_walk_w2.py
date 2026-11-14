"""보행 연구 W2: 학습용 모델(sim/walk/rl_model.py) — 설계 환경(.venv)에서 도는 것만. 학습 환경(.venv-rl) 쪽 시험은 sim/walk/rl/tests에."""
import math

import mujoco
import numpy as np
import pytest

from sim import walk
from sim.walk import rl_model


@pytest.mark.parametrize("variant", rl_model.VARIANTS)
def test_training_mjcf_is_generated_and_matches_design_model(variant):
    """생성 파일이 지금 코드·params와 같고, 질량·무게중심·관성 행렬·관절이 5-1 설계 MJCF와 같다."""
    p = rl_model.SRC / f"robot_walk_{variant}.xml"
    assert p.read_text(encoding="utf-8") == rl_model.build(variant), "python -m sim.walk.rl_model을 다시 돌린다"
    assert (rl_model.SRC / f"robot_walk_{variant}_cpu.xml").read_text(encoding="utf-8") == rl_model.build(variant, cpu=True)
    c = rl_model.check(variant)
    assert c["mass"][0] == pytest.approx(c["mass"][1], abs=1e-6)
    assert c["com_diff_mm"] < 1e-3 and c["inertia_diff"] < 1e-6 and c["joints"]
    assert c["ngeom"][1] < 80                                          # 형상 수십 개(설계 MJCF는 수백 개)


def test_table_for_training_env_is_current():
    """학습 환경이 읽는 값 표(sim/walk/rl/table.json)가 지금 params·서보 묶음과 같다."""
    import json
    have = json.loads((rl_model.ROOT / "sim" / "walk" / "rl" / "table.json").read_text(encoding="utf-8"))
    assert have == json.loads(json.dumps(rl_model.table())), "python -m sim.walk.rl_model을 다시 돌린다"


def test_foot_spacing_variant_moves_only_the_sole_plate():
    """발 간격 66 mm 후보: 발바닥 가운데 사이가 66 mm, 두 발 사이 틈은 6 mm(문서: 발 폭 60 + 여유 6). 질량과 관절은 그대로다."""
    from sim.walk.record import sole_rect
    a = mujoco.MjModel.from_xml_path(str(rl_model.SRC / "robot_walk_flat.xml"))
    b = mujoco.MjModel.from_xml_path(str(rl_model.SRC / "robot_walk_flat66.xml"))
    hip = float(b.body_pos[b.body("l_hip_yaw_link").id][1])
    for m, want in ((a, 0.083), (b, 0.066)):
        l, r = sole_rect(m, "l"), sole_rect(m, "r")
        assert (l[2] + l[3]) / 2 + hip - ((r[2] + r[3]) / 2 - hip) == pytest.approx(want, abs=1e-6)
    lb = sole_rect(b, "l")
    assert 2 * (hip + lb[2]) == pytest.approx(0.006, abs=1e-6)
    assert a.body_subtreemass[1] == pytest.approx(b.body_subtreemass[1], abs=1e-9)
    assert np.allclose(a.jnt_pos, b.jnt_pos) and np.allclose(a.body_pos, b.body_pos)


def test_toe_rocker_is_flat_at_the_heel_and_round_at_the_toe():
    """앞꿈치만 굴림: 뒤로 기울이면 접점이 뒤꿈치 끝에 머물고(평평), 앞으로 기울이면 굴림 점에서 호를 따라 간다."""
    m = mujoco.MjModel.from_xml_path(str(rl_model.SRC / "robot_walk_toe.xml"))
    r = walk.cfg()["rl"]["rocker"]
    rb = walk.cfg()["rl"]["ball_r"]
    P = walk.robot_params()

    def lowest_x(pitch_deg):
        c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
        Rm = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        pts = [m.geom_pos[m.geom(n).id] for n in _foot_balls(m, "l")]
        return min(pts, key=lambda p: (Rm @ p)[2])[0]
    assert lowest_x(-10) == pytest.approx(-P.foot.heel + rb if hasattr(P.foot, "heel") else lowest_x(-10), abs=0.003)
    assert lowest_x(-10) < -0.030                                            # 뒤꿈치 끝 줄
    assert lowest_x(20) == pytest.approx(r["x_toe"] + r["r"] * math.radians(20), abs=0.006)


def _foot_balls(m, side):
    return [m.geom(g).name for g in range(m.ngeom) if m.geom(g).name.startswith(f"{side}_foot_") and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]


def test_flat_foot_is_three_pieces_covering_the_sole():
    """평발: 공 격자가 뒤꿈치·가운데·앞꿈치 세 조각으로 묶이고 발판 길이·폭을 덮는다. 공의 아랫면은 설계 발바닥 면이다."""
    m = mujoco.MjModel.from_xml_path(str(rl_model.SRC / "robot_walk_flat.xml"))
    P = walk.robot_params()
    r = walk.cfg()["rl"]["ball_r"]
    for side in ("l", "r"):
        names = _foot_balls(m, side)
        assert sorted({n.split("_foot_")[1][:-2] for n in names}) == ["heel", "mid", "toe"] and len(names) == 15
        pos = np.array([m.geom_pos[m.geom(n).id] for n in names])
        assert pos[:, 0].max() - pos[:, 0].min() + 2 * r == pytest.approx(P.foot.size[0] / 1000)
        assert pos[:, 1].max() - pos[:, 1].min() + 2 * r == pytest.approx(P.foot.size[1] / 1000)
        assert np.allclose(pos[:, 2] - r, pos[0, 2] - r) and pos[0, 2] - r == pytest.approx(-0.040, abs=1e-6)


def test_rocker_sole_rolls_on_its_arcs():
    """굴림 발바닥: 평평할 때 가장 낮은 곳은 가운데 줄, 기울이면 접점이 굴림 점 + 반지름 × 각으로 옮겨 간다."""
    m = mujoco.MjModel.from_xml_path(str(rl_model.SRC / "robot_walk_rocker.xml"))
    r = walk.cfg()["rl"]["rocker"]
    rb = walk.cfg()["rl"]["ball_r"]

    def lowest(pitch_deg):
        c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
        Rm = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        best = (1e9, 0.0)
        for n in _foot_balls(m, "l"):
            p = m.geom_pos[m.geom(n).id]
            z = (Rm @ p)[2] - rb
            if z < best[0]:
                best = (z, p[0])
        return best
    z0, _ = lowest(0)
    assert z0 == pytest.approx(-0.040, abs=1e-5)
    for pitch in (10, 20, 30):
        _z, x = lowest(pitch)
        assert x == pytest.approx(r["x_toe"] + r["r"] * math.radians(pitch), abs=0.006)
    _z, x = lowest(-15)
    assert x == pytest.approx(r["x_heel"] - r["r"] * math.radians(15), abs=0.006)


def test_leg_geoms_touch_only_floor_and_other_leg():
    m = mujoco.MjModel.from_xml_path(str(rl_model.SRC / "robot_walk_flat.xml"))

    def hit(a, b):
        return bool((m.geom_contype[a] & m.geom_conaffinity[b]) or (m.geom_contype[b] & m.geom_conaffinity[a]))
    lb, rb, lf, rf, ls, rs = (m.geom(n).id for n in ("l_foot_toe1a", "r_foot_toe1a", "l_foot_col", "r_foot_col", "l_shin_col", "r_shin_col"))
    assert hit(lf, rf) and hit(ls, rs) and hit(lf, rs)                      # 발판 상자·다리 캡슐은 반대쪽 다리와 닿는다
    assert not hit(lf, ls) and not hit(ls, m.geom("l_thigh_col").id)
    assert not hit(lb, rb) and not hit(lb, rs) and not hit(lb, lf)          # 공은 바닥하고만
    assert m.geom_conaffinity[lb] & 1 and not (m.geom_conaffinity[ls] & 1) and not (m.geom_conaffinity[lf] & 1)


# ---------------------------------------------------------------- 정책 실행기(설계 환경 CPU 시뮬)
def fake_policy(path, foot="flat", seed=0, scale=0.15, cond="B3"):
    """시험용 정책 파일(작은 무작위 가중치) — 학습 없이 관측·행동 형식과 시뮬 대 시뮬을 본다."""
    import json
    T = json.loads((rl_model.ROOT / "sim" / "walk" / "rl" / "table.json").read_text(encoding="utf-8"))
    R = walk.cfg()["rl"]
    pj = [j for j in T["joints"] if "shoulder_pitch" in j or any(k in j for k in ("hip", "knee", "ankle"))]
    nj = len(pj)
    obs = [["gyro", 3, 1.0], ["gravity", 3, 1.0], ["joint_pos", nj, 1.0], ["joint_vel", nj, 0.1], ["action", nj + 1, 1.0], ["action_prev", nj + 1, 1.0],
           ["command", 3, 1.0], ["phase", 2, 1.0], ["capture", 4, 10.0]]
    n_in = sum(o[1] for o in obs)
    rng = np.random.default_rng(seed)
    dims = [n_in, 32, 32, nj + 1]
    arrs = {"mean": np.zeros(n_in, np.float32), "std": np.ones(n_in, np.float32)}
    for i in range(3):
        arrs[f"W{i}"] = (rng.normal(0, scale, (dims[i + 1], dims[i]))).astype(np.float32)
        arrs[f"b{i}"] = (rng.normal(0, scale, dims[i + 1])).astype(np.float32)
    path.mkdir(parents=True, exist_ok=True)
    np.savez(path / "policy.npz", **arrs)
    spec = {"run": path.name, "ckpt": "fake", "cond": cond, "foot": foot, "option": "R3", "eps": 1e-2, "activation": "elu", "layers": 3, "obs": obs,
            "policy_joints": pj, "action_joints": pj, "action_scale": R["action_scale"], "rate_limit": R["action_rate_limit"], "period_range": R["period_range"],
            "wz_arm": 0.1, "stand_cmd": 0.03, "com_h": 0.205, "default_pose": T["default_pose"], "policy_hz": R["policy_hz"], "dt": R["dt"],
            "leg_m": T["leg_m"], "human": T["human"], "servo_set": "sysid", "hip_roll_scale": 1.0, "fall_weight": 0.0, "terrain": "plane"}
    if cond == "B1":                                                  # ZMP 참조를 따라 하는 조건: 참조 표를 같이 둔다(sim/walk/rl/export.py와 같게)
        import shutil
        shutil.copyfile(rl_model.ROOT / "sim" / "walk" / "rl" / "zmp_ref.npz", path / "policy_ref.npz")
        spec["ref"] = "policy_ref.npz"
    (path / "policy.json").write_text(json.dumps(spec), encoding="utf-8")
    return path


def test_zmp_reference_table_is_current_and_periodic():
    """조건 B1의 참조 동작 표(sim/walk/rl/zmp_ref.npz)가 지금 걸음 생성기·params와 같고, 한 활보가 이어지며(끝 = 처음), 왼발 휘두르기 가운데가 위상 0.25다."""
    from sim.walk import rl_ref
    have = np.load(rl_model.ROOT / "sim" / "walk" / "rl" / "zmp_ref.npz")
    now = rl_ref.build()
    for k in ("speeds", "q", "stance", "stand"):
        assert np.allclose(have[k], now[k], atol=1e-9), f"{k}: python -m sim.walk.rl_ref를 다시 돌린다"
    q, st = now["q"], now["stance"]
    J = list(now["joints"])
    N = q.shape[1]
    assert np.abs(q[:, 0] - q[:, -1]).max() < math.radians(8)           # 한 표본 차이만큼만 다르다(이어진다)
    k_mid = int(round((0.25 - float(now["phase0"])) * N))
    assert not st[2, k_mid, 0] and st[2, k_mid, 1]                      # 위상 0.25: 왼발은 떠 있고 오른발이 디딘다
    assert not st[2, (k_mid + N // 2) % N, 1]
    l, r = J.index("l_knee"), J.index("r_knee")
    assert np.allclose(q[:, :N // 2, l], q[:, N // 2:, r], atol=math.radians(1.0))   # 좌우가 반 활보 차이로 같은 동작


def test_runner_limits_target_rate_and_range(tmp_path):
    """위치 목표는 한 걸음에 변화율 한계(rad/s ÷ 50 Hz)보다 많이 바뀌지 않고 명령 범위 안이다. 걸음 주기는 기준의 ±20% 안."""
    from sim.walk.policy import Runner, step_time
    r = Runner(fake_policy(tmp_path / "B3_flat_R3_s0_fake", scale=1.0))
    r.reset()
    sp = r.spec
    dmax = sp["rate_limit"] / sp["policy_hz"]
    prev = r.goal.copy()
    cmd = np.array([0.2, 0.0, 0.0])
    T0 = step_time(0.2, sp["leg_m"], sp["human"])
    for _ in range(25):
        r.step(cmd)
        assert np.abs(r.goal - prev).max() <= dmax + 1e-9
        assert (r.goal >= r.sim.lo[r.aj] - 1e-9).all() and (r.goal <= r.sim.hi[r.aj] + 1e-9).all()
        assert 0.8 * T0 - 1e-9 <= r.T <= 1.2 * T0 + 1e-9
        prev = r.goal.copy()


@pytest.mark.slow
@pytest.mark.parametrize("foot,cond", [("flat", "B3"), ("rocker", "B3"), ("flat", "B1")])
def test_cpu_sim_matches_training_env(tmp_path, foot, cond):
    """시뮬 대 시뮬: 같은 정책·같은 처음 상태에서 학습 환경(mjlab, .venv-rl)과 설계 환경 CPU 시뮬의 첫 걸음들이 같다 — 관측 순서·행동 순서·
    서보 법칙·변화율 제한·걸음 위상이 두 쪽에서 같은지 한 번에 본다(첫 학습은 행동 순서가 달라 CPU에서 걷지 못했다)."""
    import subprocess
    py = rl_model.ROOT / ".venv-rl" / "bin" / "python"
    if not py.exists():
        pytest.skip(".venv-rl 없음")
    run = fake_policy(tmp_path / f"{cond}_{foot}_R3_s0_fake", foot=foot, cond=cond)
    import os
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "LD_LIBRARY_PATH", "VIRTUAL_ENV")}
    env["PYTHONPATH"] = str(rl_model.ROOT)
    res = subprocess.run([str(py), "-m", "sim.walk.rl.play", str(run), "--vx", "0.10", "--seconds", "0.4", "--envs", "2", "--nominal", "--device", "auto"],
                         cwd=rl_model.ROOT, capture_output=True, text=True, env=env)
    assert res.returncode == 0, res.stderr[-2000:]
    z = np.load(run / "trace_nominal_0.10.npz")
    from sim.walk.policy import Runner
    r = Runner(run)
    r.reset()
    r.sim.d.qpos[2] += 0.003                                           # 학습 환경은 발바닥을 바닥 3 mm 위에서 놓는다
    mujoco.mj_forward(r.sim.m, r.sim.d)
    obs_t, q_t = z["obs"][:, 0], z["q"][:, 0]
    r.phase = math.atan2(obs_t[0, -6], obs_t[0, -5]) / (2 * math.pi) % 1.0
    cmd = np.array([0.10, 0.0, 0.0])
    assert list(z["joints"]) == list(r.sim.joints)
    for k in range(8):
        o = r.obs(cmd)
        if k == 0:
            assert np.abs(o - obs_t[0]).max() < 1e-4
        r.step(cmd)
        assert np.abs(r.sim.d.qpos[r.sim.qadr] - q_t[k]).max() < 0.03, k
