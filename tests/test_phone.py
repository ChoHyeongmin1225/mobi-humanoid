"""폰·더미 폰 모델."""
import pytest
from build123d import Location

from cad.params import load
from cad.parts import dummy_phone, phone


@pytest.fixture(scope="module")
def P():
    return load()


def test_phone_envelope_matches_spec(P):
    bb = phone.envelope(P).bounding_box()
    length, width, thickness = P.phone.s23_ultra.size
    assert (bb.size.X, bb.size.Y, bb.size.Z) == pytest.approx((width, length, thickness), abs=1e-6)
    assert not phone.is_envelope(P)  # 모서리 반경 실측값(SPEC v1.1)으로 둥글림
    e = phone.envelope(P)
    assert e.volume < length * width * thickness  # 모서리를 깎아 상자보다 작다


def test_mount_orientation(P):
    """화면(+Z) → 로봇 앞(+x), 폰 윗변(+Y) → 로봇 오른쪽(-y), 폰 오른쪽 변(+X) → 위(+z)."""
    rot = phone.mount_location(P)
    pos = lambda v: tuple(round(c, 9) for c in (rot * Location(v)).position)  # noqa: E731
    assert pos((0, 0, 1)) == (1, 0, 0)
    assert pos((0, 1, 0)) == (0, -1, 0)
    assert pos((1, 0, 0)) == (0, 0, 1)


def test_dummy_same_outside_as_phone(P):
    b = dummy_phone.body(P)
    assert len(b.solids()) == 1
    bb, pb = b.bounding_box(), phone.envelope(P, "dummy").bounding_box()
    assert tuple(bb.min) == pytest.approx(tuple(pb.min), abs=1e-6)
    assert tuple(bb.max) == pytest.approx(tuple(pb.max), abs=1e-6)


def test_dummy_mass_and_ballast_fit(P):
    s = dummy_phone.summary(P)
    assert s["mass_total"] == pytest.approx(P.dummy_phone.mass)
    assert P.dummy_phone.mass == P.phone.mass_max and tuple(P.dummy_phone.envelope) == tuple(P.phone.envelope_max)   # v1.9
    assert s["mass_ballast"] > 0
    assert 0 < s["fill"] <= 1, "추가 칸에 다 들어가지 않는다"
    # 무게중심은 폰 가운데(가로·세로)
    assert abs(s["com"][0]) < 1e-6 and abs(s["com"][1]) < 1e-6


def test_lid_fits_with_clearance(P):
    lid = dummy_phone.lid(P).bounding_box()
    ow, ol, oh = dummy_phone.layout(P)["opening"]
    c = P.print.fit_clearance
    assert lid.size.X == pytest.approx(ow - 2 * c) and lid.size.Y == pytest.approx(ol - 2 * c)
    assert lid.size.Z == pytest.approx(oh)


def test_dummy_fits_printer(P):
    bed = P.print.bed
    for part in (dummy_phone.body(P), dummy_phone.lid(P)):
        s = sorted(part.bounding_box().size)
        assert s[2] <= max(bed[0], bed[1]) and s[1] <= min(bed[0], bed[1]) and s[0] <= bed[2]


def test_dummy_ballast_is_non_magnetic_with_epoxy(P):
    """SPEC 5장: 자석에 붙지 않는 추(황동 볼) + 2액형 에폭시, 뚜껑은 M2 나사."""
    assert P.dummy_phone.weight_material == "brass"
    assert P.dummy_phone.weight_binder.startswith("epoxy")
    assert P.dummy_phone.lid == "screws_m2"
    s = dummy_phone.summary(P)
    assert s["mass_brass"] + s["mass_epoxy"] == pytest.approx(s["mass_ballast"])


def test_lid_screws_and_inserts_fit(P):
    """뚜껑은 M2 나사로 연다(SPEC 5장). 머리가 묻히고, 나사 끝이 인서트 구멍 안에 들어간다."""
    d, ins = P.dummy_phone, P.fasteners.m2_insert
    L = dummy_phone.layout(P)
    assert len(dummy_phone.screw_positions(P)) == d.screws
    assert P.fasteners.m2_countersunk.head_h < d.lid_t
    assert dummy_phone.countersink_depth(P) < d.lid_t
    tip = d.screw_length - d.lid_t
    assert ins.length <= tip <= dummy_phone.insert_hole_depth(P)
    assert dummy_phone.insert_hole_depth(P) < L["cavity"][2]
    assert dummy_phone.boss_radius(P) - ins.hole_d / 2 >= ins.wall_min
