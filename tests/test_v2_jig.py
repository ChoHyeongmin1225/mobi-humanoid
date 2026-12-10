"""v2 다리 영점 지그(cad.v2.jig): jig.json이 지금 형상으로 잰 것이고, 영점 자세에서 로봇과 겹치지 않고, 다리 관절 열둘을 ±2° 어긋나게 하면
(하나씩 · 서로 가리는 짝 · 선형 계획으로 찾은 가장 숨기 쉬운 짝 모두) 알아채고, 출력 오차로 남는 오차가 관절마다 1° 안이고, 프린터에 들어가는 한 덩어리 솔리드다.
형상이나 params를 바꾸면 python -m cad.v2.jig."""
import json

import pytest

from cad.v2 import jig
from cad.v2.params import load

P = load()


@pytest.fixture(scope="module")
def D():
    if not jig.OUT.exists():
        pytest.fail("jig.json 없음 — python -m cad.v2.jig")
    return json.loads(jig.OUT.read_text(encoding="utf-8"))


def test_jig_file_matches_the_shapes(D):
    assert D["fingerprint"] == jig.fingerprint(P), "형상이나 params가 바뀌었다 — python -m cad.v2.jig"
    assert D["params"] == vars(P.jig)


def test_no_collision_at_zero_and_every_locating_surface_is_within_the_fit_gap(D):
    z = D["zero"]
    assert z["penetration"] <= 0.02, z
    for name, g in z["surfaces"].items():
        assert g["points"] > 0, f"{name}: 영점 자세에서 닿는 로봇 면이 없다"
        assert -0.02 <= g["gap_mm"][0] <= g["nominal"] + 0.08, (name, g)
    names = set(z["surfaces"])
    for s in jig.SIDES:
        assert {f"sole_{s}", f"heel_{s}", f"pocket_{s}", f"hip_{s}", f"thigh_{s}", f"shin_{s}", f"ankle_{s}"} <= names
    assert {"torso_back", "torso_side_l", "torso_side_r"} <= names


def test_robot_goes_in_and_out_straight_without_force(D):
    ins = D["insertion"]
    assert ins["overhang_area_mm2"] == 0.0                   # 아래를 보는 면은 바닥뿐 — 지그는 바닥에서 솟은 기둥들(받침 없이 뽑히고, 곧게 들어 올리는 길이 막히지 않는다)
    assert ins["robot_min_x"] > ins["x_bot"] and ins["lift_penetration"] <= 0.02, ins
    lo, hi = D["support_z"]
    assert lo < D["com_z"] < hi, "무게중심이 받침 밖 — 눕힌 로봇이 머리 쪽으로 넘어간다"


def test_every_leg_joint_is_detected_at_plus_minus_two_degrees(D):
    J = P.jig
    singles = {(k, sg) for k in jig.JOINT_KEYS for sg in (1, -1)}
    seen = set()
    for r in D["detect"]:
        assert r["detected"], r
        if len(r["q"]) == 1:
            (k, v), = r["q"].items()
            assert abs(abs(v) - J.test_deg) < 1e-9
            seen.add((k, 1 if v > 0 else -1))
    assert seen == singles
    for r in D["worst"]:                                     # 나머지 관절 · 몸 전체를 마음대로 움직여 가장 잘 앉혀도(선형 계획 — 놓을 자리가 없으면 None: 어디에 놓아도 겹친다)
        assert (r["lp_sigma_mm"] is None or r["lp_sigma_mm"] >= J.detect) and r["detected"], r
    assert {(r["joint"], 1 if r["deg"] > 0 else -1) for r in D["worst"]} == singles


def test_remaining_error_from_print_tolerance_is_within_one_degree(D):
    for k in jig.JOINT_KEYS:
        r = D["stack"][k]
        assert r["jig_deg"] is not None and r["jig_deg"] <= 1.0, (k, r)


def test_jig_is_one_valid_solid_that_fits_the_printer(D):
    from cad.v2 import slice as slicer
    S = jig.solid(P, D["dims"])
    assert S.is_valid and len(S.solids()) == 1
    b = (slicer.ORIENT["zero_jig"][0] * S).bounding_box().size
    assert b.X < P.print.bed[0] and b.Y < P.print.bed[1] and b.Z < P.print.bed[2]
    assert [round(v, 1) for v in (b.X, b.Y, b.Z)] == D["solid"]["print_size"]


def test_manual_text_is_short():
    lines = [x for x in jig.MANUAL_TEXT.strip().splitlines() if x.strip()]
    assert 3 <= len(lines) <= 15
