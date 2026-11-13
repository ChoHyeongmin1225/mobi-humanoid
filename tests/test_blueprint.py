"""조립·설계도 페이지 데이터(cad/blueprint.py): 투영 선이 base 좌표 그대로인지, 형상 요소가 빠짐없이 나오는지."""
from cad import blueprint, fasteners
from cad.assemblies import robot
from cad.params import load
from cad.parts.stops import stop_prims


def _parts(P):
    return {p.name: p for p in robot.part_list(P)}


def test_projection_is_in_base_coordinates():
    """좌우·앞뒤·위아래가 모두 비대칭인 부품(어깨 선반)의 여섯 방향 투영 범위 = 솔리드 상자(부호·배율이 틀리면 어긋난다)."""
    P = load()
    s = _parts(P)["l_shoulder_shelf"].solid
    bb = s.bounding_box()
    lo, hi = (bb.min.X, bb.min.Y, bb.min.Z), (bb.max.X, bb.max.Y, bb.max.Z)
    views = blueprint.project(s, tuple((a + b) / 2 for a, b in zip(lo, hi)))
    for name, (_d, plane) in blueprint.VIEWS.items():
        lines = views[name]["v"] + views[name]["h"]
        assert lines, name
        for k, ax in enumerate(plane):
            i = "xyz".index(ax)
            vals = [q[j] for q in lines for j in range(k, len(q), 2)]
            assert abs(min(vals) - lo[i]) < 0.02 and abs(max(vals) - hi[i]) < 0.02, (name, ax, min(vals), max(vals), lo[i], hi[i])


def test_features_list_every_primitive_and_label_screw_holes():
    P = load()
    p = _parts(P)["l_thigh"]
    screws = [s for s in fasteners.inventory(P) if s.part == p.name]
    f = blueprint.features(P, p, screws, len(stop_prims(P, p.name)), 0)
    assert len(f["add"]) == len(p.add) and len(f["cut"]) == len(p.cut)
    holes = [c for c in f["cut"] if c["k"] == "cyl" and "sc" in c]
    assert len(holes) >= len(screws) == 16
    assert {c["t"] for c in f["cut"]} >= {"나사 구멍", "접시머리 자리", "끼움 홈", "케이블 틈"}
    assert [a["t"] for a in f["add"]].count("정지턱") == len(stop_prims(P, p.name))
