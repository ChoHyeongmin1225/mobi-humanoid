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
    assert c["ngeom"][1] < 110                                         # 형상 100개 안쪽(설계 MJCF는 수백 개) — 발바닥 공 + 다리끼리 닿는 형상 21쌍


def test_table_for_training_env_is_current():
    """학습 환경이 읽는 값 표(sim/walk/rl/table.json)가 지금 params·서보 묶음과 같다."""
    import json
    have = json.loads((rl_model.ROOT / "software" / "sim" / "walk" / "rl" / "table.json").read_text(encoding="utf-8"))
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
    lb, rb, lf, rf, ls, rs, lh = (m.geom(n).id for n in ("l_foot_toe1a", "r_foot_toe1a", "l_col_foot__0", "r_col_foot__0", "l_col_shin__6", "r_col_shin__6",
                                                         "l_col_hip_roll_link__18"))
    assert hit(lf, rf) and hit(ls, rs) and hit(lf, rs) and hit(lh, rs)      # 다리 형상은 반대쪽 다리의 것과 닿는다
    assert not hit(lf, ls) and not hit(ls, lh)                              # 같은 다리끼리는 아니다
    assert not hit(lb, rb) and not hit(lb, rs) and not hit(lb, lf)          # 공은 바닥하고만
    assert m.geom_conaffinity[lb] & 1 and not (m.geom_conaffinity[ls] & 1) and not (m.geom_conaffinity[lf] & 1)
    assert not any(m.geom(g).name.startswith(("l_foot_", "r_foot_")) and m.geom_contype[g] for g in range(m.ngeom))   # 발 마찰 무작위화(이름 l_foot_…)는 바닥 공에만 걸린다


def test_leg_collision_list_is_current():
    """다리끼리 닿는 형상 목록(생성 파일)이 지금 판정 모델·설정에서 고른 것과 같다."""
    import json
    before = json.loads(rl_model.LEG_COL.read_text(encoding="utf-8"))
    try:
        now = rl_model.leg_col_select()
    finally:
        rl_model.LEG_COL.write_text(json.dumps(before, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    assert now == before
    assert before["uncovered"] <= 0.005 * before["deep_overlap_poses"]


@pytest.mark.parametrize("variant", ["flat", "flat66"])
def test_leg_collision_shapes_match_judge_model(variant):
    """학습용 모델의 다리 자기충돌이 판정 모델과 맞는다: 고를 때와 다른 무작위 자세(범위도 조금 넓게)에서, 판정 모델에서 두 다리가 2 mm 넘게 겹치면
    학습용 모델에서도 겹치고(놓침 2% 아래), 학습용 모델에서 겹치면 판정 모델에서도 겹친다(같은 형상이라 예외 없음).
    첫 본 학습은 캡슐 근사가 고관절 롤 링크 뒤쪽을 빠뜨려 정책이 발끝을 벌리고 걸었고, 판정 모델에서 두 다리가 걸음의 44% 동안 닿았다."""
    from sim.walk import w2
    _kind, spacing = rl_model.split_variant(variant)
    J = mujoco.MjModel.from_xml_path(w2.judge_xml(variant))
    T = mujoco.MjModel.from_xml_path(str(rl_model.SRC / f"robot_walk_{variant}_cpu.xml"))
    R = walk.cfg()["rl"]["leg_col"]["ranges_deg"]
    rng = np.random.default_rng(7)
    n = 2500
    Q = {}
    for j, (lo, hi) in R.items():
        w_ = 0.1 * (hi - lo)
        a, b = np.radians(rng.uniform(lo - w_, hi + w_, (2, n)))
        Q[f"l_{j}"] = a
        Q[f"r_{j}"] = -b if j in ("hip_yaw", "hip_roll", "ankle_roll") else b

    def qpos(m):
        q = np.tile(m.qpos0, (n, 1))
        q[:, 2] = 0.5
        for j, v in Q.items():
            q[:, m.jnt_qposadr[m.joint(j).id]] = v
        return q
    oj, ot = rl_model.leg_overlaps(J, qpos(J)), rl_model.leg_overlaps(T, qpos(T))
    deep = [k for k in range(n) if oj[k] and max(x[0] for x in oj[k]) > 0.002]
    assert len(deep) > 200
    miss = [k for k in deep if not ot[k]]
    assert len(miss) <= 0.02 * len(deep), (len(miss), len(deep))
    assert not [k for k in range(n) if ot[k] and not oj[k]]


# ---------------------------------------------------------------- 정책 실행기(설계 환경 CPU 시뮬)
def fake_policy(path, foot="flat", seed=0, scale=0.15, cond="B3"):
    """시험용 정책 파일(작은 무작위 가중치) — 학습 없이 관측·행동 형식과 시뮬 대 시뮬을 본다."""
    import json
    T = json.loads((rl_model.ROOT / "software" / "sim" / "walk" / "rl" / "table.json").read_text(encoding="utf-8"))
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
        shutil.copyfile(rl_model.ROOT / "software" / "sim" / "walk" / "rl" / "zmp_ref.npz", path / "policy_ref.npz")
        spec["ref"] = "policy_ref.npz"
    (path / "policy.json").write_text(json.dumps(spec), encoding="utf-8")
    return path


def test_zmp_reference_table_is_current_and_periodic():
    """조건 B1의 참조 동작 표(sim/walk/rl/zmp_ref.npz)가 지금 걸음 생성기·params와 같고, 한 활보가 이어지며(끝 = 처음), 왼발 휘두르기 가운데가 위상 0.25다."""
    from sim.walk import rl_ref
    have = np.load(rl_model.ROOT / "software" / "sim" / "walk" / "rl" / "zmp_ref.npz")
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


def _fake_summary():
    """평가 요약과 같은 꼴의 작은 표: B3 평발은 속도가 오르며 무릎이 펴지고(18° → 6°), B5 굴림 발은 처음부터 편다. 씨앗 2개."""
    def row(v, knee, heel, fell=0):
        a = {"n": 2, "fell": fell, "n_ok": 2 - fell}
        if fell < 2:
            a.update(speed=[0.95 * v, 0.01], midstance_knee_deg=[knee, 1.0], swing_knee_peak_deg=[30 + 40 * v, 2.0], heel_strike_ratio=[heel, 0.0], toe_off_ratio=[1.0, 0.0],
                     step_length_L=[1.2 * v, 0.01], step_time=[0.3, 0.0], fall_ratio=[0.1, 0.0], cot=[4.0, 0.1], face_w_rms_dps=[12.0, 1.0], sway=[0.005, 0.0],
                     trunk_roll_amp_deg=[1.5, 0.1], step_width=[0.07, 0.0])
        return a
    speeds = [0.10, 0.20, 0.25, 0.30, 0.40]
    g = lambda cond, foot, knees, heels, fell=(): {"cond": cond, "foot": foot, "runs": [], "top_speed": 0.30, "stops_nm_max": {},
                                                   "by_speed": {f"{v:.2f}": row(v, k, h, 2 if v in fell else 0) for v, k, h in zip(speeds, knees, heels)}}
    return {"walk_version": "0.2", "speeds": speeds, "groups": {
        "B3_flat_R3": g("B3", "flat", (18.0, 12.0, 8.0, 6.0, 5.0), (0.2, 0.7, 0.9, 1.0, 1.0), fell=(0.40,)),
        "B5_rocker_R3": g("B5", "rocker", (5.0, 5.0, 4.0, 4.0, 6.0), (1.0, 1.0, 1.0, 1.0, 1.0)),
        "B3_flat_R3_h5x06": g("B3", "flat", (19.0, 13.0, 9.0, 7.0, 6.0), (0.2, 0.7, 0.9, 1.0, 1.0)),
        "B3_flat_R3_s1_try9": g("B3", "flat", (1.0,) * 5, (1.0,) * 5)},
        "robust": {"B5_rocker_R3": {"n": 1000, "fell": 20, "fell_ratio": 0.02, "fell_by_push_ns": {"0.0~0.2": [0, 200], "0.8~1.0": [20, 200]}, "by_speed": {},
                                    "fell_within_2s_of_push": 18, "fell_by_speed": {"0.10": [0, 400], "0.40": [20, 380]},
                                    "stops": {"l_knee:hi": {"nm_max": 9.0, "avg10_nm_max": 5.5, "runs": 20}}, "stops_walking": {"l_knee:hi": {"nm_max": 0.31, "avg10_nm_max": 0.2, "runs": 4}},
                                    "phone_n_p50": 1.0, "phone_n_p99": 1.4, "phone_n_max": 2.1, "phone_avg_n_p50": 0.5, "phone_avg_n_p99": 0.7, "phone_avg_n_max": 0.9,
                                    "n_backlash": 500, "fell_backlash": 12, "bl_phone_n_p50": 4.8, "bl_phone_n_p99": 10.6, "bl_phone_avg_n_p99": 6.7}},
        "push": {"B5_rocker_R3": {"front": [0.9, 1.1], "back": [0.4, 0.6], "left": [1.0, 1.2], "right": [1.0, 1.1], "vx": 0.1, "n": 2}},
        "turn": {"B5_rocker_R3@0.15@1.2": {"fell": 0, "n": 2, "n_180": 1, "t_180": 2.9, "yaw_rate": 1.08, "self_contact_ratio": 0.021}}}


def test_bumpy_floor_is_long_enough_for_the_fastest_walk():
    """요철 바닥 평가: 가장 빠른 명령으로 끝까지 걸어도 높이장 안에 있다(가운데서 출발하던 판은 0.35 m/s부터 모든 정책이 바닥 끝을 걸어 나가 '넘어짐'으로 셌다)."""
    C = walk.cfg()["w2"]
    room = (rl_model.BUMPS_HALF - rl_model.BUMPS_EDGE) - rl_model.BUMPS_START
    assert room >= 1.1 * max(C["speeds"]) * C["sweep_seconds"]
    assert abs(rl_model.BUMPS_START) < rl_model.BUMPS_HALF - rl_model.BUMPS_EDGE


def test_tiny_backlash_runs_count_as_gear_model_runs():
    """무작위 평가 표: 틈이 아주 작게 뽑힌 실행(0.0045° → 예전 기록은 0.00)도 기어 모형을 넣은 실행으로 센다 — 백래시 없는 쪽의 폰 하중에 섞이지 않는다."""
    from sim.walk import w2
    seg = [{"vx": 0.2, "wz": 0.0, "pushed": False, "done": True}]
    row = lambda bl, gear, ph: {"run": "B5_rocker_R3_s1", "group": "B5_rocker_R3", "seed": 1, "fell": False, "fell_at": None, "speeds": [0.2], "wz": [0.0],
                                "push": {"t": 3.0, "ns": 0.1, "deg": 0.0}, "rand": {"backlash_deg": bl, **({} if gear is None else {"gear_model": gear})},
                                "phone_n": ph, "phone_avg_n": ph, "stops": {}, "segments": seg}
    T = w2.robust_table([row(0.0, False, 1.0), row(0.0045, True, 4.0), row(0.3, True, 5.0)])["B5_rocker_R3"]
    assert T["n_backlash"] == 2 and T["phone_avg_n_max"] == 1.0 and T["bl_phone_avg_n_max"] == 5.0
    T = w2.robust_table([row(0.0, None, 1.0), row(0.3, None, 5.0)])["B5_rocker_R3"]                    # 예전 결과 파일(gear_model 없음)
    assert T["n_backlash"] == 1 and T["phone_avg_n_max"] == 1.0


def test_evaluation_can_run_in_two_parts_and_merge(tmp_path, monkeypatch):
    """평가를 본 묶음과 변형 묶음으로 나눠 돌리고 합친다: 이름 고르기(정규식)가 두 벌을 겹치지 않게 가르고, 합친 파일은 줄을 모두 담으며, 겹치면 멈춘다."""
    import json
    import re
    from sim.walk import w2
    names = ["B2_flat_R3_s1", "B5_rocker_R3_s12", "B5_rocker_R3_s1_facew1", "B3_flat_R3_s2_h5x06", "B4_rocker_R3_s3_h3m1", "B1_flat_R3_s4"]
    main = [n for n in names if re.search(w2.MAIN_RUNS[3:], n)]
    var = [n for n in names if re.search(w2.VAR_RUNS[3:], n)]
    assert main == names[:2] and var == names[2:]
    monkeypatch.setattr(w2, "REP", tmp_path)
    put = lambda k, t, x: (tmp_path / f"walk_w2_{k}{t}.json").write_text(json.dumps(x), encoding="utf-8")
    put("sweep", "_main", {"rows": [{"run": "B2_flat_R3_s1", "vx": 0.2}]}); put("sweep", "_var", {"rows": [{"run": "B1_flat_R3_s4", "vx": 0.2}]})
    put("robust", "_main", {"rows": [{"run": "B2_flat_R3_s1"}], "n": 5}); put("robust", "_var", {"rows": [{"run": "B1_flat_R3_s4"}], "n": 5})
    put("push", "_main", {"B2_flat_R3_s1": {"vx": 0.1}}); put("push", "_var", {"B1_flat_R3_s4": {"vx": 0.1}})
    put("turn", "_main", [{"run": "B2_flat_R3_s1"}]); put("turn", "_var", [{"run": "B1_flat_R3_s4"}])
    done = w2.merge(["_main", "_var"])
    assert done == {"sweep": 2, "robust": 2, "push": 2, "turn": 2}
    assert len(json.loads((tmp_path / "walk_w2_sweep.json").read_text())["rows"]) == 2 and json.loads((tmp_path / "walk_w2_robust.json").read_text())["n"] == 5
    assert sorted(json.loads((tmp_path / "walk_w2_push.json").read_text())) == ["B1_flat_R3_s4", "B2_flat_R3_s1"]
    put("turn", "_var", [{"run": "B2_flat_R3_s1"}])
    with pytest.raises(AssertionError):
        w2.merge(["_main", "_var"])


def test_h2_numbers_come_from_the_summary():
    """가설 표: 변형·시험 묶음은 빼고, 두 천장 사이(0.20~0.30)의 무릎 10°·뒤꿈치 80% 판정과 0.10 → 0.30 변화가 요약의 숫자 그대로다."""
    from sim.walk import w2
    H = w2.hypotheses(_fake_summary())["H2"]
    assert sorted(H) == ["B3_flat_R3", "B5_rocker_R3"]
    assert H["B3_flat_R3"]["between"] == {"knee_le_10": False, "heel_ge_0.8": False}          # 0.20에서 12°, 뒤꿈치 70%
    assert H["B5_rocker_R3"]["between"] == {"knee_le_10": True, "heel_ge_0.8": True}
    assert H["B3_flat_R3"]["trend"]["knee_0.10_to_0.30"] == -12.0
    assert "0.40" not in H["B3_flat_R3"]                                                       # 모두 넘어진 속도는 지표가 없다


def test_report_tables_are_valid_markdown():
    """보고서 표: 줄마다 칸 수가 머리줄과 같고, 넘어진 씨앗은 칸에 적히며, 결과가 없는 평가는 빈 표 대신 한 줄 글이 된다."""
    from sim.walk import w2_report as R
    S = _fake_summary()
    txt = R.build(S)
    blocks = [b for b in txt.split("\n\n") if b.startswith("| ")]
    assert len(blocks) >= 10
    for b in blocks:
        n = {line.count("|") for line in b.splitlines()}
        assert len(n) == 1, b[:200]
    assert "넘어짐 2/2" in R.by_speed(S, "midstance_knee_deg")
    assert "try9" not in txt and "h5x06" not in R.glance(S)
    assert "0.6배" in txt and "(요철 바닥 결과 없음)" in txt
    assert "| 0.15 m/s로 걸으며 | 1.2 | 0/2 | 1.08 | 90 | 2.9 (1/2) | 2 |" in R.turn(S)
    assert "2.0" in R.robust(S) and "18/20" in R.robust(S) and "12/500" in R.robust(S)
    assert "| 1.00 | 1.40 | 2.10 | 0.70 | 0.90 | 4.80 | 10.60 | 6.70 |" in R.robust_loads(S)    # 폰 하중은 백래시 없는 실행과 기어 모형 실행을 따로
    # 정지턱: 10 ms 평균(사양서 잣대)과 응력 비(= 0.2 × 0.124 ÷ 2.0), 넘어지는 동안의 하중(9.0·5.5)은 걷는 표에 넣지 않는다
    S["stop_design"] = {"l_knee:hi": {"servo_nm": 2.0, "ratio_at_servo": 0.124, "falls_max_nm": 4.122}, "l_hip_pitch:hi": {"servo_nm": 1.59, "ratio_at_servo": 0.098, "falls_max_nm": 15.761}}
    assert "| B5 · 굴림 발 | 왼 무릎 · 굽히는 쪽 | 4/980 | 0.20 | 0.01 | 2.00 | 4.12 | 0.3 |" in R.robust_stops(S) and "9.0" not in R.robust_stops(S) and "5.5" not in R.robust_stops(S)
    assert "20/380" in R.robust_speed(S)
    assert R.stops(S) == "걷는 동안 정지턱에 닿은 조건이 없다."
    S["groups"]["B3_flat_R3"]["stops"] = {"l_hip_pitch:hi": {"nm_max": 40.1, "avg10_nm_max": 8.1, "runs": 2, "events": 3, "impulse_nms_max": 0.0401, "speeds": [0.4, 0.45]}}
    assert "| B3 · 평발 | 왼 고관절 피치 · 다리를 뒤로 뻗는 쪽 | 0.40, 0.45 | 2 | 3 | 40.1 | 8.10 | 0.50 | 1.59 | 15.76 | 40.1 |" in R.stops(S)
    assert R.stop_label("r_knee:lo") == "오른 무릎 · 펴는 쪽" and R.stop_label("l_ankle_pitch:lo") == "왼 발목 피치 · 발끝을 올리는 쪽"      # 방향은 params joint_ranges의 주석
    assert R.stop_label("r_hip_roll:lo") == "오른 고관절 롤 · 바깥으로 벌리는 쪽" and R.stop_label("l_hip_roll:lo") == "왼 고관절 롤 · 안으로 모으는 쪽"
    P = walk.robot_params()
    assert P.joint_ranges["r_hip_pitch"][1] > 0 > P.joint_ranges["r_ankle_pitch"][0] and P.joint_ranges["r_hip_roll"][0] < -P.joint_ranges["r_hip_roll"][1] and P.joint_ranges["l_hip_roll"][1] > -P.joint_ranges["l_hip_roll"][0]
    from sim.walk import w2
    assert w2.stop_ratio(S["stop_design"], "l_hip_pitch:hi", 16.22) == pytest.approx(1.0, abs=0.002) and w2.stop_ratio(S["stop_design"], "neck_pan:hi", 1.0) is None
    S["groups"]["B5_rocker_R3"]["by_speed"]["0.20"].update(phone_n=[2.0, 0.1], phone_avg_n=[0.8, 0.0], bl_n=2, bl_fell=1, bl_phone_n=[4.5, 0.0], bl_phone_avg_n=[1.9, 0.0])
    ph = R.phone(S, limit=10 / 3)
    assert "2.0 / 0.8" in ph and "4.5 / 1.9 (넘어짐 1/2)" in ph and "3.33 N" in ph
    assert "0.90 / 1.10" in R.push(S)
    assert "| 앞으로 밀림 (N·s, 최소 / 중앙) | 뒤로 밀림" in R.push(S)          # 머리글은 미는 방향이다(front = 앞으로 밀린다) — '앞에서 밀림'이라고 적으면 반대 뜻이 된다
    # 변형 절: 변형을 건 바탕 묶음과 그 변형만 나란히, 지금 걸음(B0) 줄은 넣지 않는다
    S["push"]["B0_flat_spec"] = {"front": [0.5, 0.6], "back": [0.5, 0.6], "left": [0.5, 0.7], "right": [0.5, 0.7], "vx": 0.1, "n": 1}
    S["push"]["B3_flat_R3_h5x06"] = {"front": [1.5, 1.6], "back": [0.9, 1.0], "left": [1.1, 1.2], "right": [1.1, 1.2], "vx": 0.1, "n": 2}
    pv = R.push(S, "push", R.VAR, b0=False)
    assert "고관절 롤 한계 0.6배" in pv and "B0" not in pv and "B0" in R.push(S)
    assert "### 변형 — 밀림 회복(걷는 중)" in R.build(S) and "### 변형 — 무작위 1,000회" in R.build(S)


def test_w3_table_groups_combinations_and_costs():
    """W3 조합 표: 묶음 이름에서 서보 구성·발·발 간격을 읽고, 변형·다른 조건은 빼고, 서보 값·질량 차는 params의 서보 표에서 나온다(W1 = 고관절 피치 둘을 W150으로)."""
    from sim.walk import w3
    a = lambda cot: {"n": 2, "fell": 0, "n_ok": 2, "speed": [0.28, 0.0], "midstance_knee_deg": [3.0, 0], "heel_strike_ratio": [1.0, 0], "cot": [cot, 0], "face_w_rms_dps": [20.0, 0],
                     "phone_n": [1.5, 0], "sat_ratio_max": [0.3, 0], "self_contact_ratio": [0.0, 0]}
    g = lambda cot, top: {"runs": ["a", "b"], "top_speed": top, "by_speed": {"0.30": a(cot)}}
    S = {"groups": {"B5_flat_R3": g(3.1, 0.40), "B5_rocker_R3": g(2.8, 0.40), "B5_rocker66_W1": g(2.7, 0.45), "B5_toe_W2": g(2.9, 0.45), "B5_rocker_R3_facew1": g(2.0, 0.5), "B3_flat_R3": g(3.8, 0.3)},
         "robust": {"B5_rocker_R3": {"fell_ratio": 0.012}}, "push": {"B5_rocker_R3": {"front": [0.9, 1.0], "back": [0.4, 0.5], "left": [1.0, 1.1], "right": [1.0, 1.1]}}}
    T = w3.table(S)
    assert sorted(T["combos"]) == ["B5_flat_R3", "B5_rocker66_W1", "B5_rocker_R3", "B5_toe_W2"]
    r = T["combos"]["B5_rocker66_W1"]
    assert (r["foot"], r["spacing_mm"], r["option"]) == ("rocker", 66, "W1")
    P = walk.robot_params()
    assert r["price_diff_usd"] == pytest.approx(2 * (P.actuators.XC430W150.price - P.actuators.XL430.price), abs=0.01) and T["combos"]["B5_flat_R3"]["price_diff_usd"] == 0
    assert T["combos"]["B5_rocker_R3"]["push_min_ns"] == 0.4 and T["combos"]["B5_rocker_R3"]["robust_fell_ratio"] == 0.012
    assert T["main_effects"]["foot=rocker"]["n"] == 2 and T["main_effects"]["option=R3"]["cot"] == pytest.approx(2.95)
    md = w3.table_md(T)
    assert {line.count("|") for line in md.splitlines() if line.startswith("| W1")} == {21}
    assert {line.count("|") for line in md.splitlines() if line.startswith("| 서보 구성 | 발 |")} == {21}    # 머리줄과 칸 수가 같다(가장 빠른 걸음 두 칸, 옆 흔들림·발바닥 평평한 시간)
    assert {line.count("|") for line in md.splitlines() if line.startswith(("| 요인", "| 발 간격 |", "| 발 |"))} == {13}   # 주 효과 표도


def test_w3_g1_reading_uses_the_smallest_command_that_reaches_the_goal_speed():
    """관문 G1 읽기: '0.30 m/s'는 명령이 아니라 실제 속도로도 본다 — 실제 속도가 0.30 m/s 이상이 되는 가장 작은 명령에서 무릎·옆 흔들림을 읽고,
    넘어짐은 속도 스윕과 무작위 실행을 따로 센다. 0.45 m/s 명령까지 0.30 m/s를 못 내면 미달(속도)."""
    from sim.walk import w3
    a = lambda sp, knee, sway=0.004, fell=0: {"n": 2, "fell": fell, "n_ok": 2 - fell, "bl_fell": 0, "speed": [sp, 0.0], "midstance_knee_deg": [knee, 0.5], "sway": [sway, 0.0]}
    g = lambda rows: {"runs": ["a", "b"], "by_speed": rows}
    S = {"groups": {"B5_rocker_R3": g({"0.30": a(0.28, 2.0), "0.35": a(0.33, 2.5), "0.40": a(0.37, 3.0)}),          # 0.35 m/s 명령에서 0.33 m/s
                    "B5_flat_W1": g({"0.30": a(0.25, 2.0), "0.35": a(0.27, 2.0), "0.40": a(0.29, 2.0)}),             # 끝까지 0.30 m/s를 못 낸다
                    "B5_toe66_W2": g({"0.30": a(0.31, 12.0), "0.35": a(0.35, 3.0)}),                                  # 0.30 m/s 명령에서 이미 내지만 무릎 12°
                    "B5_flat66_R3": g({"0.30": a(0.31, 3.0, sway=0.010), "0.40": a(0.36, 3.0, fell=1)}),             # 옆 흔들림 10 mm, 다른 속도에서 넘어짐
                    "B3_flat_R3": g({"0.30": a(0.31, 3.0)})},
         "robust": {"B5_rocker_R3": {"n": 1000, "fell": 0, "n_backlash": 489, "fell_backlash": 0}, "B5_toe66_W2": {"n": 1000, "fell": 3, "n_backlash": 489, "fell_backlash": 2}}}
    G = w3.g1(S)
    assert sorted(G["combos"]) == ["B5_flat66_R3", "B5_flat_W1", "B5_rocker_R3", "B5_toe66_W2"]
    r = G["combos"]["B5_rocker_R3"]
    assert r["cmd"]["speed"] == 0.28 and r["act"]["cmd"] == 0.35 and r["pass"] and r["pass_robust"]
    r = G["combos"]["B5_flat_W1"]
    assert r["act"] is None and not r["pass"] and r["ok"] == {"speed": False, "knee": False, "sway": False, "fell_sweep": True}
    r = G["combos"]["B5_toe66_W2"]
    assert r["act"]["cmd"] == 0.30 and not r["ok"]["knee"] and not r["pass"] and (r["robust_fell_nogear"], r["robust_n_nogear"]) == (1, 511)
    r = G["combos"]["B5_flat66_R3"]
    assert not r["ok"]["sway"] and not r["ok"]["fell_sweep"] and r["sweep_fell"] == 1
    md = w3.g1_md(G)
    assert {line.count("|") for line in md.splitlines() if line.startswith("|")} == {12}
    assert "| 미달 — 속도 |" in md and "미달 — 무릎 |" in md and "미달 — 옆 흔들림·넘어짐 |" in md and "없음(0.45까지)" in md and "0/1000 (0/511)" in md


def test_quality_check_flags_awkward_gaits():
    """걸음 모양 점검: 숫자(속도·무릎)가 좋아도 절뚝이거나 기운 걸음은 걸린다 — 한도는 params/walk.yaml w2.quality."""
    from sim.walk import w2
    good = {"run": "A", "model": "judge", "vx": 0.20, "fell": False, "self_contact_ratio": 0.0, "toe_out_deg": 3.0, "toe_out_diff_deg": 1.0, "foot_tilt_deg": 0.5,
            "step_len_asym": 0.05, "trunk_roll_mean_deg": -0.4, "trunk_roll_amp_deg": 1.0, "arm_amp_diff_deg": 1.0, "arm_offset_deg": 2.0, "arm_lr_corr": -0.95,
            "face_w_rms_dps": 8.0, "phone_n": 1.5}
    limp = {**good, "run": "B", "step_len_asym": 1.5, "trunk_roll_mean_deg": -3.0, "arm_lr_corr": 0.8}
    other_speed = {**limp, "run": "A", "vx": 0.45}                                    # 보는 속도가 아니면 세지 않는다
    q = w2.quality([good, limp, other_speed, {**good, "run": "C", "fell": True}],
                   turns=[{"run": "A", "vx": 0.15, "wz": 1.2, "yaw_rate": 0.6, "fell": False}, {"run": "A", "vx": 0.0, "wz": 1.2, "yaw_rate": 0.1, "fell": False}])
    assert q["A"] == [(0.15, "yaw_track@1.2", 0.5, 0.8)]                              # 제자리 돌기는 보지 않고, 걸으며 돌기만
    assert sorted(k for _v, k, _x, _l in q["B"]) == ["arm_lr_corr", "step_len_asym", "trunk_roll_mean_deg"]
    assert q["C"] == [(0.2, "넘어짐", None, None)]
    assert "걸린 것 없음" not in w2.quality_table(q) and "B: " in w2.quality_table(q)
    # 팔: 다리와 박자가 어긋났거나(크게 흔들 때만 따진다) 너무 크게 흔들면 걸린다
    arms = [{**good, "run": "D", "arm_amp_deg": 15.0, "arm_leg_corr": -0.2}, {**good, "run": "E", "arm_amp_deg": 4.0, "arm_leg_corr": -0.2},
            {**good, "run": "F", "arm_amp_deg": 33.0, "arm_leg_corr": -0.9}, {**good, "run": "G", "arm_amp_deg": 20.0, "arm_leg_corr": -0.9}]
    qa = w2.quality(arms)
    assert [k for _v, k, _x, _l in qa["D"]] == ["arm_leg_corr"] and qa["E"] == [] and [k for _v, k, _x, _l in qa["F"]] == ["arm_amp_deg"] and qa["G"] == []


def test_foot_flat_ratio_sees_heel_edge_walking():
    """디딘 동안 발바닥이 평평한 시간의 비율: 닿을 때 발끝을 20° 들고 디딘 시간의 60% 동안 내려놓는 걸음은 0.4쯤, 평평하게 딛는 걸음은 1.0.
    평발에서 뒤꿈치 닿기 보상이 '뒤꿈치 모서리로 서 있는 걸음'을 만드는 것을 보려는 값이다."""
    import sys
    from pathlib import Path as _P
    sys.path.insert(0, str(_P(__file__).parent))
    from test_walk import synth
    from sim.walk import metrics as M, w2
    c = walk.cfg()["metrics"]

    def measure(lg):
        steps, _mask = M.find_steps(lg, c["contact_on"], c["contact_off"], c["min_gap_s"], c["min_run_s"])
        return w2.posture(lg, steps[c["skip_first"]:len(steps) - c["skip_last"]])
    flat = measure(synth())
    assert flat["foot_flat_ratio"] == pytest.approx(1.0) and abs(flat["foot_pitch_ic_deg"]) < 0.01
    lg = synth()
    steps, _mask = M.find_steps(lg, c["contact_on"], c["contact_off"], c["min_gap_s"], c["min_run_s"])
    for st in steps:                                                      # 닿는 순간 20° → 디딘 시간의 60%에 0°
        n = min(st.k_to, len(lg.t)) - st.k_ic
        ang = np.radians(20.0) * np.clip(1.0 - np.arange(n) / (0.6 * n), 0.0, 1.0)
        R = lg.foot_R[st.side][st.k_ic:st.k_ic + n]
        R[:, 0, 0], R[:, 2, 0], R[:, 0, 2], R[:, 2, 2] = np.cos(ang), np.sin(ang), -np.sin(ang), np.cos(ang)
    heel = measure(lg)
    assert heel["foot_flat_ratio"] == pytest.approx(0.46, abs=0.04)       # 2° 아래로 내려온 뒤(54%부터)만 평평
    assert heel["foot_pitch_ic_deg"] == pytest.approx(20.0, abs=0.5) and abs(heel["foot_pitch_to_deg"]) < 0.01


def test_push_recovery_distance_is_judged_against_the_policys_own_walk():
    """밀림 시험의 '걷기를 이어 갔는가'는 그 정책이 밀리지 않고 간 거리의 moved_min(0.8) 넘게 갔는가로 본다 — 명령 거리(속도 × 시간)가 아니다.
    0.10 m/s 명령을 0.076 m/s로 따르는 정책이 밀지 않아도 '못 버팀(0.0 N·s)'으로 나왔었다."""
    from sim.walk import w2
    assert w2.kept_walking(0.60, 0.72) and not w2.kept_walking(0.55, 0.72)            # 밀리지 않고 0.72 m를 가는 정책: 0.58 m 넘게 가면 버틴 것
    assert w2.kept_walking(0.0, 0.0)                                                    # 서 있기: 거리를 따지지 않는다


def test_mirror_rules_match_a_mirrored_robot(tmp_path):
    """좌우 거울상 규칙(학습의 대칭 증강이 쓰는 sim/walk/rl/mirror.py): 로봇 상태를 실제로 좌우로 뒤집어(몸통 자세·속도, 관절, 걸음 위상, 지난 행동, 명령)
    낸 관측이 원래 관측에 규칙을 건 것과 같다. 규칙이 한 칸이라도 틀리면 대칭 증강이 틀린 표본을 가르친다."""
    from sim.walk.policy import Runner
    from sim.walk.rl import mirror
    r = Runner(fake_policy(tmp_path / "B3_flat_R3_s0_fake"))
    sim, m, d, sp = r.sim, r.sim.m, r.sim.d, r.spec
    jp, js = mirror.joint_map(sim.joints)
    for i, j in enumerate(sim.joints):                                       # 이름으로 정한 부호가 모델의 관절 축과 맞는가(y축 = 그대로, x·z축 = 반대)
        assert js[i] == (1 if abs(m.jnt_axis[m.joint(j).id][1]) > 0.5 else -1), j
    perm, sign = mirror.group_map([(o[0], o[1]) for o in sp["obs"]], sp["policy_joints"])
    ap, asg = mirror.action_map(sp["action_joints"], r.n_act)
    perm, sign, ap, asg, jp, js = (np.array(x) for x in (perm, sign, ap, asg, jp, js))
    assert sorted(perm) == list(range(73)) and (sign[perm] * sign == 1).all() and (perm[perm] == np.arange(73)).all()      # 두 번 비추면 제자리
    rng = np.random.default_rng(3)
    for _ in range(5):
        r.reset()
        q = r.default + rng.uniform(-0.3, 0.3, len(sim.joints))
        quat = rng.normal(size=4) * [1.0, 0.15, 0.15, 0.5]
        quat[0] = abs(quat[0]) + 1.0
        quat /= np.linalg.norm(quat)
        pos, vlin, vang, qd = rng.uniform(-1, 1, 3) * [0.5, 0.5, 0.0] + [0, 0, 0.2], rng.uniform(-0.3, 0.3, 3), rng.uniform(-1, 1, 3), rng.uniform(-2, 2, len(sim.joints))
        a1, a2, phase, cmd = rng.uniform(-1, 1, r.n_act), rng.uniform(-1, 1, r.n_act), float(rng.uniform()), rng.uniform(-1, 1, 3) * [0.4, 0.03, 1.2]

        def put(pos, quat, vlin, vang, q, qd, a1, a2, phase):
            d.qpos[:3], d.qpos[3:7], d.qvel[:3], d.qvel[3:6] = pos, quat, vlin, vang
            d.qpos[sim.qadr], d.qvel[sim.vadr] = q, qd
            r.a1, r.a2, r.phase = a1, a2, phase
        put(pos, quat, vlin, vang, q, qd, a1, a2, phase)
        o1 = r.obs(cmd)
        put(pos * [1, -1, 1], quat * [1, -1, 1, -1], vlin * [1, -1, 1], vang * [-1, 1, -1], js * q[jp], js * qd[jp], asg * a1[ap], asg * a2[ap], (phase + 0.5) % 1.0)
        o2 = r.obs(cmd * [1, -1, -1])
        assert np.abs(o2 - sign * o1[perm]).max() < 5e-3, np.abs(o2 - sign * o1[perm]).argmax()   # 모델의 좌우 차(무게중심 0.16 mm)만큼만 다르다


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
    env["PYTHONPATH"] = os.pathsep.join(str(rl_model.ROOT / d) for d in ("hardware", "software")) + os.pathsep + str(rl_model.ROOT)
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


def test_video_knows_every_foot_kind():
    """영상 도구가 발 종류마다 이름을 갖고(설계 발판·발판 후보 포함), 발바닥 덩어리는 조각마다 닫힌 기둥(꼭짓점 8, 삼각형 12)이다."""
    from sim.walk import rl_model, video
    for kind in ("flat", "rocker", "toe", rl_model.PLATE, *rl_model.SOLES):
        assert kind in video.FOOT_KO, kind
    V, F = video._extrude([(0.0, 0.0), (0.01, 0.001), (0.01, 0.008), (0.0, 0.008)], -0.02, 0.03, base=8)
    assert len(V) == 8 and len(F) == 12 and min(min(f) for f in F) == 8 and max(max(f) for f in F) == 15
    edges = {}
    for f in F:                                               # 모서리마다 삼각형 둘(닫힌 면), 방향은 서로 반대
        for i in range(3):
            e = (f[i], f[(i + 1) % 3])
            edges[e] = edges.get(e, 0) + 1
    assert all(n == 1 and (b_, a_) in edges for (a_, b_), n in edges.items())


def test_result_page_reads_report_tables():
    """결과 보고서 페이지가 보고서 md의 표를 그대로 가져온다(관문 G1 뒤 단계 — 숫자를 원본에 옮겨 적지 않는다)."""
    from sim.walk import result_page as rp
    t = rp.md_table("walk_final#3-1:1")
    assert t.startswith('<div class="scroll"><table class="res">') and "학습 때 모델" in t and t.count("<tr>") >= 10
    t2 = rp.md_table("walk_foot_plate#11:1", "txt facs")
    assert 'class="txt facs"' in t2 and "<b>설계 발판</b>" in t2 and "52 mm" in t2
    with pytest.raises(AssertionError):
        rp.md_table("walk_final#3-1:9")


def test_result_page_fills_every_placeholder(tmp_path, monkeypatch):
    """보행 결과 보고서 페이지: 원본(web/walk_result)의 {{자리}}가 모두 요약에서 채워지고, 단계 결과 표는 줄마다 칸 수가 같다(평가 결과가 있을 때만)."""
    from sim.walk import result_page as R
    if not (R.SWEEP.exists() and R.SUMMARY.exists() and R.VID.exists()):
        pytest.skip("평가 결과(out/reports/walk_w2_sweep.json)나 영상이 없다")
    D, V = R.collect()
    assert V["b2.straight"].endswith("/10") and V["b5r.top"] != "–" and set(D["seeds"]) == {"b2f", "b2r", "b3f", "b3r", "b4f", "b4r", "b5f", "b5r"}
    tb = R.result_table(V, R.TABLES["b3"])
    assert tb.count("<tr>") == 3 and len({row.count("<td>") for row in tb.split("<tr>")[2:]}) == 1
    monkeypatch.setattr(R, "OUT", tmp_path)
    page = R.build().read_text(encoding="utf-8")
    assert "{{" not in page and page.count("<video") >= 20 and "<title>보행 결과 보고서</title>" in page
    assert all((tmp_path / f).exists() for f in __import__("json").loads((tmp_path / "files.json").read_text(encoding="utf-8")))
