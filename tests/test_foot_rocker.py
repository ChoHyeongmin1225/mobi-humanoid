"""굴림 발판(params foot_parts.rocker — v0.18, 관문 G1의 사용자 결정 '발 = 굴림 발'): 옆모습 · 접촉 조각 · 설계 모델 · 걷기 모델 · 출력 · 고무 패드.

발바닥 모양은 한 곳(cad.parts.leg.sole_height·sole_pieces)에서 나와 CAD 고체, 설계 모델의 바닥 접촉 상자, 걷기 모델(판정용 상자·학습용 공)로 간다.
W2·W3 단계 평가에서 판정 모델의 굴림 호만 따로 만들어져 발판 끝을 8 mm 넘었던 일(스스로 정한 것 109)을 되풀이하지 않게, 여기서 서로 맞는지 본다.
"""
import math
import re

import numpy as np
import pytest

from cad.params import load
from cad.parts import leg


SAG_MAX = 0.35      # 접촉 조각(현)이 호에서 안쪽으로 벗어나는 한도(mm) — 반지름 52 mm를 10°로 나누면 0.20, 끝의 짧은 조각을 앞 조각에 붙인 12.6° 조각은 0.32


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def A(P):
    from cad.assemblies import robot as rb
    return rb.assembly(P)


def test_rocker_is_the_design(P):
    """관문 G1(2026-11-17): 발은 굴림 발. 값이 빠지면 평발로 돌아가므로(코드가 그렇게 돼 있다) 여기서 잡는다."""
    R = leg.rocker(P)
    assert R is not None
    x0, xm, x1 = leg.sole_x(P)
    xa, xb = R.flat
    assert x0 < xm < xa < 0 < xb < R.toe_end < x1                 # 발목 축은 평평한 구간 안
    assert leg.support_x(P) == (xa, xb)


def test_profile(P):
    """옆모습: 가운데는 평평, 두 호는 평평한 구간에 접해 이어지고(꺾임 없음) 끝으로 갈수록 올라간다. 판 살은 어디서나 min_plate 이상이고
    앞꿈치 호의 끝(toe_end)이 바로 판 살이 min_plate가 되는 자리다. 뒤꿈치 호는 홈의 앞 끝에서 끝난다."""
    R = leg.rocker(P)
    x0, xm, x1 = leg.sole_x(P)
    xa, xb = R.flat
    h = lambda x: leg.sole_height(P, x)
    assert all(h(x) == 0.0 for x in np.linspace(xa, xb, 21))
    for xp, sg, r, end in ((xa, -1, R.heel_r, xm), (xb, 1, R.toe_r, R.toe_end)):
        xs = np.linspace(xp, end, 40)
        hs = [h(x) for x in xs]
        assert all(b >= a - 1e-12 for a, b in zip(hs, hs[1:]))
        assert h(xp + sg * 0.01) < 1e-5                           # 접한다(0.01 mm 나가서 올라간 높이 ≈ 0.01² ÷ 2r)
        assert h(end) == pytest.approx(r - math.sqrt(r * r - (end - xp) ** 2))
    t = float(P.skeleton.foot_plate)
    thick = lambda x: t - leg.sole_height(P, x, printed=True)
    assert min(thick(x) for x in np.linspace(xm, x1, 400)) >= R.min_plate - 1e-9      # 힘을 받는 구간(뒤꿈치 호 끝 ~ 발판 앞 끝)
    assert thick(R.toe_end) == pytest.approx(R.min_plate, abs=0.05)
    assert thick(xm) >= R.min_plate
    # 홈 밖 바깥 띠와 앞 끝은 맨 출력물(패드 없음). 바깥 띠는 뒤로 갈수록 띄워 얇아진다(힘을 받지 않는 턱) — 그래도 네 층은 남는다
    assert h(xm - 1e-9) == pytest.approx(R.strip_h) and h(x0) == pytest.approx(R.get("strip_h_end", R.strip_h)) and h(x1) == R.tip_h
    assert thick(x0) >= 4 * P.print.layer - 1e-9
    assert leg.sole_height(P, x1, printed=True) == R.tip_h - P.foot.sole_pad


def test_tip_and_strip_stay_clear_in_walking(P):
    """맨 출력물인 앞 끝과 바깥 띠는 걸음이 쓰는 각에서는 닿지 않는다: 앞 끝 모서리는 발끝을 walk_toe_deg까지 내려도 떠 있고(앞꿈치 호로 구르는 동안),
    바깥 띠의 뒤 아래 모서리는 뒤꿈치 호가 끝나는 각을 지나서야 닿는다(그 전에는 고무 호로만 디딘다)."""
    from cad.foot_figure import facts
    R = leg.rocker(P)
    F = facts(P)
    assert R.walk_toe_deg <= F["tip_touch_deg"] < F["toe_deg"], F
    assert F["strip_touch_deg"] > F["heel_deg"], F


def test_pieces_follow_profile(P):
    """접촉 조각: 두 끝이 옆모습 위에 있고(호를 현으로 — 가운데는 호보다 조금 안쪽), 뒤꿈치 홈의 앞 끝과 toe_end에서 끊기며, 발판 밖으로 나가지 않는다."""
    R = leg.rocker(P)
    x0, xm, x1 = leg.sole_x(P)
    pcs = leg.sole_pieces(P)
    kinds = [pc["part"] for pc in pcs]
    assert kinds.count("mid") == 1 and kinds.count("tip") == 1 and kinds.count("strip") == 1 and "heel" in kinds and "toe" in kinds
    fy = P.foot.size[1]
    y0, y1 = P.foot.offset_out - fy / 2, P.foot.offset_out + fy / 2
    for pc in pcs:
        (ax, az), (bx, bz) = pc["a"], pc["b"]
        assert x0 - 1e-9 <= ax < bx <= x1 + 1e-9, pc
        assert y0 - 1e-9 <= pc["y"][0] < pc["y"][1] <= y1 + 1e-9
        if pc["part"] in ("heel", "toe", "mid"):
            assert az == pytest.approx(leg.sole_height(P, ax), abs=1e-9) and bz == pytest.approx(leg.sole_height(P, bx), abs=1e-9)
            mid = leg.sole_height(P, (ax + bx) / 2)
            assert -1e-9 <= (az + bz) / 2 - mid <= SAG_MAX, pc             # 현은 호보다 안쪽(발 쪽) — 바깥으로 불거지지 않는다
    heel = [pc for pc in pcs if pc["part"] == "heel"]
    toe = [pc for pc in pcs if pc["part"] == "toe"]
    assert min(pc["a"][0] for pc in heel) == pytest.approx(xm) and max(pc["b"][0] for pc in toe) == pytest.approx(R.toe_end)
    strip = next(pc for pc in pcs if pc["part"] == "strip")
    assert strip["a"] == pytest.approx((x0, R.get("strip_h_end", R.strip_h))) and strip["b"] == pytest.approx((xm, R.strip_h))      # 뒤 끝을 더 띄운 띠
    assert strip["y"] == (P.foot_parts.heel_notch.y_out, y1)


def _design_model(P):
    import mujoco
    from sim.stage3 import gate31 as g31
    from cad import ROOT
    return mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{g31.resolve(P, 'R3')['variant']}.xml"))


def test_design_model_contact(P):
    """설계 모델(sim/mjcf/robot_stage3_*.xml)의 발 접촉 상자 = sole_pieces 그대로(왼발, 오른발은 y 대칭). 접촉 상자의 바깥 범위는 발판 사각형."""
    import mujoco
    from sim.stage3.model import SOLE_PIECE, sole_ids
    from sim.walk.record import sole_rect
    m = _design_model(P)
    off = P.leg.axis_offsets.ankle_roll_sole
    pcs = leg.sole_pieces(P)
    for side, sy in (("l", 1.0), ("r", -1.0)):
        ids = sole_ids(m, side)
        assert len(ids) == len(pcs)
        for pc in pcs:
            (cx, cy, cz), half, ang = leg.piece_box(pc, float(P.foot.sole_pad))
            nm = f"{side}_foot__" + SOLE_PIECE[pc["part"]] + ("abcdefgh"[pc["k"] - 1] if pc["k"] else "")
            g = m.geom(nm).id
            assert g in ids
            assert np.allclose(m.geom_pos[g] * 1000, [cx, sy * cy, off[2] + cz], atol=1e-3), nm
            assert np.allclose(m.geom_size[g] * 1000, half, atol=1e-3), nm
            assert np.allclose(m.geom_quat[g], [math.cos(ang / 2), 0, math.sin(ang / 2), 0], atol=1e-6), nm
        fx, fy = P.foot.size
        x0, x1, ya, yb, z = (1000 * v for v in sole_rect(m, side))
        lo, hi = sorted((sy * (P.foot.offset_out - fy / 2), sy * (P.foot.offset_out + fy / 2)))
        assert (x0, x1, ya, yb, z) == pytest.approx((P.foot.offset_fwd - fx / 2, P.foot.offset_fwd + fx / 2, lo, hi, off[2]), abs=1e-3)


def test_judge_model_plate_boxes_off_floor(P, A):
    """판정 모델: 발판의 평평한 외곽 상자(굽은 아랫면보다 아래로 나온다)는 바닥과 닿지 않고, 받침판·덧살처럼 발판 위로 올라온 형상과 접촉 조각은 닿는다."""
    import mujoco
    from sim.walk import w2
    m = mujoco.MjModel.from_xml_path(w2.judge_xml(w2.base_name()))
    foot = {p.name: p for p in A["parts"]}["l_foot"]
    z_top = min(pr.bounds()[0][2] for pr in foot.add) + P.skeleton.foot_plate
    for side in ("l", "r"):
        for i, pr in enumerate(foot.add):
            g = m.geom(f"{side}_foot__{i}").id
            plate = pr.bounds()[1][2] <= z_top + P.stage2_checks.bed_tol
            assert bool(m.geom_conaffinity[g] & 1) == (not plate), (side, i)
        b = m.body(f"{side}_foot").id
        soles = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b and "_foot__sole" in m.geom(g).name]
        assert soles and all(m.geom_conaffinity[g] & 1 for g in soles)


def test_walk_models_use_the_same_sole(P):
    """걷기 모델: 발 종류 'plate'(설계 발판)는 판정용이 설계 판정 모델 그대로이고, 학습용 공 줄은 같은 옆모습 위에 놓인다(공의 아랫면이 접촉면에 접한다).
    params/walk.yaml rl.built_sole이 가리키는 후보(그 모양으로 배운 정책이 있다)는 설계 발판과 같은 값이다."""
    import mujoco
    from cad import ROOT
    from sim import walk
    from sim.walk import rl_model, w2
    assert rl_model.own_kind() == rl_model.PLATE and rl_model.PLATE in rl_model.VARIANTS
    assert w2.judge_xml(rl_model.PLATE) == w2.judge_xml(w2.base_name())
    C = walk.cfg()["rl"]
    built = C["built_sole"]
    a, b = rl_model.sole_shape(built), rl_model.sole_shape(rl_model.PLATE)
    for k in ("flat", "heel_r", "toe_r", "toe_end", "tip_h", "strip_h", "seg_deg", "tail_deg"):
        assert a[k] == pytest.approx(b[k]), k
    m = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_walk_{rl_model.PLATE}.xml"))
    off = P.leg.axis_offsets.ankle_roll_sole
    R = leg.rocker(P)
    x0, xm, x1 = leg.sole_x(P)
    xa, xb = R.flat
    foot = m.body("l_foot").id
    n = 0
    for g in range(m.ngeom):
        nm = m.geom(g).name
        if m.geom_bodyid[g] != foot or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_SPHERE:
            continue
        x, _y, z = m.geom_pos[g] * 1000
        r = m.geom_size[g][0] * 1000
        hz = z - off[2]                                           # 평평한 접촉면 위 공 가운데 높이
        if "toetip" in nm:
            want = R.tip_h + r
        elif "heelstrip" in nm:
            want = leg.strip_height(P, x) + r                    # 띠 아랫면은 뒤로 갈수록 높다 — 공 자리의 높이
        elif x < xa:                                              # 뒤꿈치 호: 호의 가운데에서 (heel_r − r)만큼
            assert math.hypot(x - xa, hz - R.heel_r) == pytest.approx(R.heel_r - r, abs=1e-3), nm
            n += 1
            continue
        elif x > xb:
            assert math.hypot(x - xb, hz - R.toe_r) == pytest.approx(R.toe_r - r, abs=1e-3), nm
            n += 1
            continue
        else:
            want = r
        assert hz == pytest.approx(want, abs=1e-3), nm
        n += 1
    assert n >= 3 * 7


def test_foot_solid_and_pad(P, A):
    """발판 고체: 굽은 아랫면이 옆모습대로 깎였고(단면 넓이로 확인), 고무 패드는 발판과 겹치지 않으며 두께가 sole_pad, 뒤꿈치 홈의 앞 끝 ~ toe_end에만 있다."""
    parts = {p.name: p for p in A["parts"]}
    F = A["frames"]
    R = leg.rocker(P)
    x0, xm, x1 = leg.sole_x(P)
    foot, pad = parts["l_foot"].solid, parts["l_foot_pad"].solid
    bb = foot.bounding_box()
    assert bb.min.Z - F["sole"] == pytest.approx(P.foot.sole_pad, abs=1e-6)        # 평평한 가운데가 가장 낮다(출력물 아랫면 = 접촉면 + 패드)
    assert (foot & pad).volume < 1e-3
    pb = pad.bounding_box()
    assert pb.min.X == pytest.approx(xm, abs=1e-6) and pb.max.X == pytest.approx(R.toe_end, abs=1e-6)
    assert pb.min.Z - F["sole"] == pytest.approx(0.0, abs=1e-6)
    hz = max(leg.sole_height(P, xm), leg.sole_height(P, R.toe_end))
    assert pb.max.Z - F["sole"] == pytest.approx(hz + P.foot.sole_pad, abs=1e-6)   # 가장 높은 곳 = 호의 끝 + 패드 두께
    from build123d import Box, Pos
    for x in (xm + 1.0, 0.0, R.toe_end - 1.0, R.toe_end + 2.0, x0 + 1.0):          # 얇은 판으로 잘라 가장 낮은 곳을 본다
        cut = foot & (Pos(x, F["hy"] + P.foot.offset_out, F["sole"] + 10.0) * Box(0.02, 200.0, 30.0))
        lo = cut.bounding_box().min.Z - F["sole"] - P.foot.sole_pad
        assert lo == pytest.approx(leg.sole_height(P, x, printed=True), abs=0.02), x


@pytest.mark.slow
def test_support_only_under_the_sole(P, A):
    """출력: 발판은 평평한 가운데를 베드에 놓고 뽑고, 서포트는 굽은 아랫면(support_under 아래에서 시작하는 면)에만 선다 — 그 위(받침판·정지턱 갈비·덧살·앞 턱)에는 없다."""
    from cad import checks2 as ck
    p = {q.name: q for q in A["parts"]}["l_foot"]
    assert p.print_up == "+z" and p.support_under > 0
    sc = P.stage2_checks
    s = ck.on_bed(p.solid, p.print_up)
    ov = ck.overhangs(s, P.print.overhang_deg, sc.small_hole_r, sc.bed_tol)
    low = [o for o in ov if o[2] <= p.support_under]
    high = [o for o in ov if o[2] > p.support_under]
    assert sum(a for a, w, z in low) > 1000.0                     # 두 호 + 앞 끝 + 바깥 띠
    assert sum(a for a, w, z in high) < 1.0, high
    assert not [q.name for q in A["parts"] if q.support_under and not q.name.endswith("_foot")]


@pytest.mark.slow
def test_top_ribs_clear_the_ankle(P, A):
    """발판 윗면에 더한 덧살과 앞 턱은 발목 롤 범위 + 정지턱 여유 끝까지 발목 묶음·서보와 닿지 않는다(틈 ≥ stop_check.servo_gap_min)."""
    import cad.stage2 as s2
    parts = {p.name: p for p in A["parts"]}
    F = A["frames"]
    from cad.parts.prim import union
    z_top = F["sole"] + P.foot.sole_pad + P.skeleton.foot_plate
    R = leg.rocker(P)
    new = [pr for pr in parts["l_foot"].add if pr.kind == "box" and abs(pr.bounds()[0][2] - z_top) < 1e-6 and abs(pr.bounds()[1][2] - (z_top + R.rib.h)) < 1e-6]
    assert len(new) >= 2
    top = union(pr.solid() for pr in new)
    stop = float(P.stage2_checks.stop_margin)
    rng = P.joint_ranges.l_ankle_roll
    for roll in (rng[0] - stop, rng[0], 0.0, rng[1], rng[1] + stop):
        loc = s2.pose_location(A, {"l_ankle_roll": roll})
        t = loc(parts["l_foot"]) * top
        for n in ("l_ankle_link", "l_ankle_roll_servo", "l_ankle_pitch_servo"):
            assert t.distance_to(loc(parts[n]) * parts[n].solid) >= P.stop_check.servo_gap_min, (roll, n)


@pytest.mark.slow
def test_stand_tolerates_spec_com_error(P):
    """서 있는 자세는 굴림 발판의 평평한 구간 안에서만 안정이다. 서기 자세에서 발목을 더 숙여(stance.stand_lean_deg) 서보 처짐으로 물러난 무게중심을
    구간 가운데로 되돌리면 SPEC 10장의 앞뒤 무게중심 오차 ±5 mm에서 서기 시나리오가 버틴다(10.2 V, 서보 구성 R3). 숙이지 않으면 뒤쪽 −5 mm에서
    넘어진다(스스로 정한 것 115). 고관절 각은 그대로여야 한다 — 펴면 전원이 꺼져 무너질 때 발목 서보가 고관절 롤 가드에 닿는다."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.gate import _Override
    assert P.stance.stand_lean_deg > 0
    st = sc.stand_pose(P)
    assert st["l_hip_pitch"] == -st["l_knee"] / 2                                               # 고관절은 그대로(가드 판정이 이 각에 걸려 있다)
    assert st["l_hip_pitch"] + st["l_knee"] + st["l_ankle_pitch"] == pytest.approx(-P.stance.stand_lean_deg)
    opt = g31.resolve(P, "R3")
    kw = {"volts": 10.2, "kinds": opt["kinds"], "gear": None}
    for err in (-P.stage3.random.com_mm, P.stage3.random.com_mm):
        with _Override(P.stage3.com_x_est, {"enabled": True, "stand_imu": True}):
            _sim, ok = sc.stand(P, opt["variant"], rand={"com_mm": np.array([float(err), 0.0, 0.0])}, sim_kw=kw)
        assert ok, err


def _r3(P):
    from sim.stage3 import gate31 as g31
    opt = g31.resolve(P, "R3")
    return opt, {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"]}


@pytest.mark.slow
def test_squat_tolerates_rear_com_error(P):
    """쪼그려 앉기: 깊이 굽힌 무릎의 처짐으로 무게중심이 물러나므로 균형 자리를 평평한 구간 가운데보다 앞에 둔다(stance.squat_balance_fwd_mm).
    가운데 그대로면 무게중심이 뒤로 4 mm 넘게 어긋난 로봇이 내려가다 뒤꿈치 호로 구른다(무작위 64벌 가운데 6벌 — 스스로 정한 것 115)."""
    from sim.stage3 import scenarios as sc
    assert P.stance.squat_balance_fwd_mm > 0
    opt, kw = _r3(P)
    for err in (-4.5, 4.5):
        _sim, ok = sc.squat(P, opt["variant"], rand={"com_mm": np.array([err, 0.0, 0.0])}, sim_kw=kw)
        assert ok, err


@pytest.mark.slow
def test_single_leg_continues_from_estimator(P):
    """한 발 서기: 앞뒤 무게중심 추정을 켠 채(기본) 무게중심이 앞뒤로 4.5 mm 어긋난 로봇도 버틴다. 동작을 시작할 때 추정이 옮겨 놓은
    서기 자세에서 이어 가지 않고 실제 무게중심으로 다시 잡으면 명령이 10 mm 넘게 튀어 굴림 발판에서는 호 위로 구른다(스스로 정한 것 115)."""
    from sim.stage3 import scenarios as sc
    assert P.stage3.com_x_est.enabled
    opt, kw = _r3(P)
    L = P.stage3.single_leg31
    phases = [(L.shift, "shift"), (L.lift, "lift"), (L.hold, "hold"), (L.lower, "lower"), (L.back, "back"), (L.stand, "stand")]
    for err in (-4.5, 4.5):
        _sim, ok, _lean = sc.single_leg(P, opt["variant"], "r", rand={"com_mm": np.array([err, 0.0, 0.0])}, lean_min=0.0, phases=phases, sim_kw=kw)
        assert ok, err
