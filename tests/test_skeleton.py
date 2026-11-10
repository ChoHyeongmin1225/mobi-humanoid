"""단계 1 골격·상자 모델(cad/assemblies/skeleton.py)과 SPEC 숫자."""
import pytest

from cad import refs
from cad.assemblies import skeleton as sk
from cad.params import load
from cad.stage1 import CRIT, metrics


@pytest.fixture(scope="module")
def P():
    return load()


def test_joint_table_matches_spec(P):
    ids = sorted(j.id for j in P.joints.values())
    assert ids == list(range(1, 21))
    assert P.joints.r_elbow.axis == "x" and P.joints.neck_pan.axis == "z" and P.joints.r_knee.axis == "y"
    # SPEC 3장: 버스 가지 7개, 가지마다 서보 3개 이하
    branches = {}
    for j in P.joints.values():
        branches.setdefault(j.branch, []).append(j.id)
    assert len(branches) == 7
    assert max(len(v) for v in branches.values()) <= 3
    assert set(P.joint_ranges) == set(P.joints)


def test_ranges_contain_zero_and_mirror(P):
    for name, (lo, hi) in P.joint_ranges.items():
        assert lo <= 0 <= hi, name
    for name, r in P.joint_ranges.items():
        if not name.startswith("r_"):
            continue
        l_ = P.joint_ranges["l_" + name[2:]]
        if P.joints[name].axis == "y":
            assert tuple(l_) == tuple(r), name
        else:  # x·z축은 좌우가 뒤집힌다
            assert tuple(l_) == (-r[1], -r[0]), name


def test_mass_split_adds_up(P):
    b, ms = P.mass_budget_g, P.mass_split_g
    pr = ms.prints
    per_side = pr.shoulder + pr.upper_arm + pr.forearm_hand + pr.hip + pr.thigh + pr.shin + pr.ankle + pr.foot
    assert pr.torso + pr.neck + 2 * per_side == pytest.approx(b.other_prints)
    e = ms.electronics
    assert P.torso.controller.mass + e.torso_misc + e.cables_torso + 2 * (e.cables_leg + e.cables_arm) == \
        pytest.approx(b.electronics_cables)


@pytest.mark.parametrize("placement", sk.PLACEMENTS)
def test_total_mass_equals_budget(P, placement):
    b = P.mass_budget_g
    total = b.servos + b.head + b.battery + b.electronics_cables + b.other_prints
    assert sk.total_mass(sk.build(P, placement)) == pytest.approx(total, abs=1.0)   # 예산은 g 단위(서보 1,193.6 → 1,194)
    assert total <= b.total_max


def test_height_and_leg_chain(P):
    F = sk.frames(P)
    lo, hi = P.refs_mm.height_allow
    assert lo <= F["head_top"] - F["sole"] <= hi
    assert -F["sole"] == P.leg.thigh + P.leg.shin + P.leg.ankle_pitch_height


def test_stage1_size_criterion(P):
    """SPEC 11장 단계 1: 키·머리 폭·다리 길이·어깨 폭 오차 10% 이내."""
    rows = metrics(P, sk.build(P, "backpack"), refs.calibrate(P))
    gate = [r for r in rows if r["gate"]]
    assert {r["key"] for r in gate} == {"height", "head_width", "hip_pitch_height", "shoulder_outer_width"}
    for r in gate:
        assert abs(r["err"]) <= CRIT, r


def _inside(inner, outer):
    return all(abs(inner.center[k] - outer.center[k]) + inner.size[k] / 2 <= outer.size[k] / 2 + 1e-9
               for k in range(len(sk.XYZ)))


def _overlap(a, b):
    return all(abs(a.center[k] - b.center[k]) < (a.size[k] + b.size[k]) / 2 - 1e-9 for k in range(len(sk.XYZ)))


@pytest.mark.parametrize("placement", sk.PLACEMENTS)
def test_electronics_fit(P, placement):
    links = sk.build(P, placement)
    boxes = {b.name: b for b in links["base_link"].boxes}
    torso, bat, oc = boxes["torso"], boxes["battery"], boxes["opencr"]
    assert _inside(bat, torso)
    inner = [bat, oc, boxes["neck_pan_servo"], boxes["r_hip_yaw_servo"], boxes["l_hip_yaw_servo"]]
    for i, a in enumerate(inner):
        for b in inner[i + 1:]:
            assert not _overlap(a, b), (a.name, b.name)
    W, D, H = P.torso.size
    wmax, dmax, hmax = P.torso.size_max
    if placement == "backpack":
        assert torso.size == (D, W, H)
        assert _inside(oc, boxes["backpack"])
    else:
        assert _inside(oc, torso)
        assert torso.size[1] <= wmax and torso.size[0] <= dmax and torso.size[2] <= hmax
