"""XL430 모델 외형이 공식 STEP과 0.1 mm 이내로 일치(단계 0 완료 기준).

공식 STEP이 vendor/robotis/에 있어야 한다(`python -m cad.vendor fetch`). 약 3분 걸린다.
"""
import pytest
from build123d import Compound

from cad import compare
from cad.params import load
from cad.parts import xl430
from cad.vendor import FILES, sha256

CRIT = 0.1  # mm, SPEC 11장 단계 0

pytestmark = pytest.mark.slow


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def shapes(P):
    try:
        v = xl430.vendor(P)
    except FileNotFoundError as e:
        pytest.skip(str(e))
    return xl430.model(P), Compound(v.solids())


def test_vendor_file_is_the_official_one(P):
    from cad import ROOT
    path = ROOT / P.servo.step_file
    if not path.exists():
        pytest.skip("공식 STEP 없음")
    assert sha256(path) == FILES[P.servo.step_file]["sha256"]


def test_model_is_single_solid_with_spec_body(P, shapes):
    m, _ = shapes
    body = xl430.body(P)
    bb = body.bounding_box()
    assert (bb.size.X, bb.size.Y, bb.size.Z) == pytest.approx(P.servo.body, abs=1e-6)
    assert len(m.solids()) == 1


def test_bbox(shapes):
    m, v = shapes
    d = compare.bbox_diff(m, v)
    assert max(abs(x) for x in d.values()) <= CRIT, d


@pytest.mark.parametrize("axis", ["x", "y", "z"])
def test_silhouette(shapes, axis):
    m, v = shapes
    sm, sv = compare.silhouette(m, axis), compare.silhouette(v, axis)
    assert compare.outline_distance(sm, sv) <= CRIT


def test_vendor_inside_model(shapes):
    """원본 겉면이 모델 밖으로 0.1 mm 넘게 나가지 않는다(모델 = 원본을 감싸는 바깥 모양)."""
    m, v = shapes
    c = compare.containment(v, m)
    assert c["max_out"] <= CRIT, c


def test_holes_and_discs(P, shapes):
    m, v = shapes
    rows = compare.compare_features(P, v, m, CRIT)
    missing = [r["name"] for r in rows if not (r["found_vendor"] and r["found_model"])]
    assert not missing, missing
    for r in rows:
        assert r["center_err"] <= CRIT and r["d_err"] <= CRIT, r
        if "depth_err" in r:
            assert r["depth_err"] <= CRIT, r


def test_frames(P):
    f = xl430.frames(P)
    assert f["horn"].position.Z == pytest.approx(P.servo.geometry.horn.face_z)
    assert f["idler"].position.Z == pytest.approx(P.servo.geometry.idler.face_z)
