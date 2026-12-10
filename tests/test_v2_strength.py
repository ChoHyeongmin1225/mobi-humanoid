"""v2 다리 출력물 강도 · 휨 점검(cad.v2.strength · sim.v2.loads).

- strength.json이 지금 형상에서 나온 것인가(부품 지문 — 형상이나 v2 params를 바꾸면 python -m sim.v2.loads → python -m cad.v2.strength를 다시).
- 단면 성질을 손으로 셀 수 있는 두 경우(판 · 구멍 뚫린 판)와 실제 CAD의 평평한 판(요크 판)에서 대조한다.
- 굽힘 응력 식이 σ = M c / I와 같다.
- 하중 기록이 서 있을 때 로봇 무게를 바닥 힘으로 되돌려준다.
- 보강(2026-12-10)으로 닿은 목표: 걷기 · 밀림 · 스톨 · 넘어짐(20 ms) 안전율과 걷기의 휨 — 목표 아래로 남긴 것은 strength.KNOWN_SHORT뿐.
- 다리 출력 부품의 나사 구멍(접시머리 포함)에서 바깥 가장자리까지 1.5 mm 넘는 살(형상에서 바로 잰다 — 열린 앞 끝의 몸체 나사처럼 가장자리를 뚫는 구멍이 다시 생기지 않게).
"""
import json
from pathlib import Path

import numpy as np
import pytest

from cad.v2 import leg, strength
from cad.v2.params import load

POLICY = Path(__file__).resolve().parents[1] / "software" / "sim" / "v2" / "policy"


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def solids(P):
    return leg.parts(P)


def test_json_matches_shapes(P, solids):
    """strength.json의 부품 지문(삼각망 부피 · 겉 상자)이 지금 CAD와 같고, 재료 값 · 필요 안전율이 코드와 같다."""
    D = json.loads(strength.JSON.read_text(encoding="utf-8"))
    assert D["fingerprint"] == strength.fingerprint(P, solids), "형상이 바뀌었다 — python -m sim.v2.loads → python -m cad.v2.strength"
    assert D["material"] == json.loads(json.dumps(strength.MAT, ensure_ascii=False))
    assert D["need"] == strength.NEED and D["version"] == P.version
    assert {s["part"] for s in D["sections"]} == set(strength.PARTS)
    assert all(f["sf"] < f["need"] for f in D["findings"])


def test_loads_come_from_the_board_policy():
    """하중(sim.v2.loads)을 낸 정책이 보드에 올린 정책 하나다 — 정책을 바꾸면 python -m sim.v2.loads → python -m cad.v2.strength를 다시."""
    run = json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))["run"]
    D = json.loads(strength.JSON.read_text(encoding="utf-8"))
    assert D.get("policy") == [run], f"strength.json의 하중은 정책 {D.get('policy')}에서 — 보드는 {run}"
    assert f"정책 {run})" in D["method"]


def test_plate_section_by_hand():
    """24 × 3 판(상자 24 × 10 × 3)을 길이 방향으로 자르면: 넓이 72, 2차 모멘트 24·3³/12 = 54 · 3·24³/12 = 3456.
    출력 설정(겉 1.25 mm 꽉, 안쪽 15 %): 안쪽 21.5 × 0.5가 15 %만 찬다 → 72 − 0.85 · 10.75 = 62.86 mm²."""
    import trimesh
    m = trimesh.creation.box((24.0, 10.0, 3.0))
    polys = strength.section(m, 1, 1, 0.0)
    assert len(polys) == 1
    p = strength.props(polys)
    I = sorted([p["Iuu"], p["Ivv"]])
    assert p["A_full"] == pytest.approx(72.0, rel=1e-6)
    assert I[0] == pytest.approx(54.0 * 62.86 / 72.0, rel=0.25)          # 출력 설정을 넣은 값(안쪽이 비어 조금 작다)
    full = strength.props(polys, infill=1.0)
    assert full["A"] == pytest.approx(72.0, rel=1e-6)
    assert sorted([full["Iuu"], full["Ivv"]]) == pytest.approx([54.0, 3456.0], rel=1e-6)
    assert p["A"] == pytest.approx(72.0 - 0.85 * 21.5 * 0.5, rel=1e-3)


def test_holed_plate_section_by_hand():
    """20 × 20 × 2 판에 Ø5 구멍: 구멍 가운데를 지나는 단면은 넓이 (20 − 5) · 2 = 30, 판 면 안의 2차 모멘트 2 · (20³ − 5³) / 12 = 1312.5, 두께 방향 15 · 2³/12 = 10."""
    from build123d import Box, Cylinder
    solid = Box(20, 20, 2) - Cylinder(2.5, 4)
    polys = strength.section(strength.mesh_of(solid), 0, 1, 0.0)
    full = strength.props(polys, infill=1.0)
    assert len(polys) == 2
    assert full["A"] == pytest.approx(30.0, rel=2e-3)
    assert sorted([full["Iuu"], full["Ivv"]]) == pytest.approx([10.0, 1312.5], rel=3e-3)


def test_cad_yoke_plate_and_walls(P, solids):
    """실제 CAD: 요크 판(요 혼과 뒤 귀 사이, x = −16)은 폭 2 · (서보 폭/2 + 틈 + 옆벽) · 두께 yoke_plate의 판이고, 그 밑으로 옆벽 둘(두께 yoke_wall[0], 롤 축 위
    yoke_wall[1]까지)이 붙어 ㄷ자다 — 넓이를 손으로 센 값과 견준다."""
    from cad.v2 import leg as lg
    L, g = P.leg, lg.geom(P)
    m = strength.mesh_of(solids["hip_yoke"])
    t, (wt, wz) = L.yoke_plate, L.yoke_wall
    width = 2 * (g.w / 2 + P.print.clearance + wt)
    zb = float(g.yaw[2]) - t
    plate = strength.props(strength.section(m, 0, -1, -16.0 + strength.EPS, ((-200, -200, zb + 1e-3), (200, 200, 200))), infill=1.0)
    assert plate["A"] == pytest.approx(width * t, rel=0.01)
    assert sorted([plate["Iuu"], plate["Ivv"]]) == pytest.approx([width * t ** 3 / 12, t * width ** 3 / 12], rel=0.02)
    whole = strength.props(strength.section(m, 0, -1, -16.0 + strength.EPS), infill=1.0)
    assert whole["A"] == pytest.approx(width * t + 2 * wt * (zb - (g.C[2] + wz)), rel=0.01)


def test_bending_stress_is_mc_over_i():
    """판 24 × 3에 얇은 쪽으로 굽히는 모멘트 1 N·m만: σ = M c / I = 1000 · 1.5 / 54 = 27.8 MPa. 누르는 힘 72 N만: σ = 1 MPa."""
    from shapely.geometry import box
    Pp = strength.props([box(-12, -1.5, 12, 1.5)], infill=1.0)
    Pp["L"] = 20.0
    n, eu, ev = strength.basis(2, 1)                               # 단면 평면 (u, v) = (x, y), 법선 z
    sig, tau, eq = strength.stress(Pp, np.array([[0, 0, 0, 1.0, 0, 0]]), n, eu, ev)       # x축 둘레 모멘트 → v(= y, 두께 3)로 바뀌는 응력
    assert sig[0] == pytest.approx(1000 * 1.5 / 54.0, rel=1e-6) and tau[0] == pytest.approx(0.0, abs=1e-9)
    sig, _, _ = strength.stress(Pp, np.array([[0, 0, 72.0, 0, 0, 0]]), n, eu, ev)
    assert sig[0] == pytest.approx(1.0, rel=1e-6)


@pytest.mark.skipif(not (POLICY / "policy.json").exists(), reason="내보낸 정책이 없다")
def test_loads_standing_weight():
    """서 있는 2초(처음 1초는 빼고): 바닥이 두 발을 미는 힘의 합 = 로봇 무게(1.306 kg × 9.81), 두 발목이 받는 힘 = 무게 − 두 발의 무게."""
    from sim.v2 import loads
    r = loads.standing_reaction(2.0)
    assert r["grf"][2] == pytest.approx(r["weight"], rel=0.01)
    assert abs(r["grf"][0]) < 0.05 * r["weight"] and abs(r["grf"][1]) < 0.05 * r["weight"]
    assert r["ankle_sum"][2] == pytest.approx(r["weight"] - r["foot_weight"], rel=0.02)


def test_targets_reached():
    """목표(strength.TARGETS · FLEX_TARGET)를 넘는다 — 못 미친 것은 알려진 것(KNOWN_SHORT: 요 혼 나사산)뿐이다."""
    D = json.loads(strength.JSON.read_text(encoding="utf-8"))
    short = strength.shortfalls(D)
    assert short, "목표 아래가 하나도 없다면 KNOWN_SHORT를 지운다"
    unknown = [x for x in short if not x[5]]
    assert not unknown, f"목표 아래: {unknown}"
    f = strength.flex_status(D)
    assert f["typical"] <= strength.FLEX_TARGET["typical"] and f["peak"] <= strength.FLEX_TARGET["peak"], f
    assert D["targets"]["short"] == [list(x) for x in short]


def test_screw_holes_keep_material_to_the_edge(P, solids):
    """나사 구멍마다 나사 몸통 층과 접시머리 층에서 구멍 벽 → 부품의 바깥 가장자리(큰 구멍 · 자리 포함, 이웃 나사 구멍은 따로)까지 1.5 mm 넘는 살."""
    rows = strength.hole_edges(P, solids)
    assert len(rows) == sum(len(it["pts"]) for it in strength.interfaces(P))
    bad = [r for r in rows if min(r["shank"], r["head"]) < 1.5]
    assert not bad, bad
