"""단계 2.1 C: 가지별 케이블 구간과 길이(동봉 180 mm로 되는 곳, 새로 만들 곳)."""
from cad import cables
from cad.params import load


def test_every_servo_is_on_a_segment():
    rows = cables.lengths(load())
    names = " ".join(r["name"] for r in rows)
    for key in ("목 팬", "목 틸트", "어깨 피치", "어깨 롤", "팔꿈치", "고관절 요", "롤", "피치", "무릎", "발목 피치", "발목 롤"):
        assert key in names


def test_lengths_and_cable_choice():
    P = load()
    for r in cables.lengths(P):
        assert r["need"] > 0
        assert (r["make_mm"] is None) == (r["need"] <= P.cables.bundled_mm)
        assert r["need"] >= r["poly"] + P.cables.margin_per_joint * len(r["joints"])


def test_shin_feed_passes_hip_twice():
    """정강이 가지 시작 케이블은 골반 세 관절을 지난다 → 고관절에 두 가닥(고관절 가지 + 정강이 가지)."""
    rows = cables.lengths(load())
    feed = next(r for r in rows if r["branch"] == "l_shin" and "허브" in r["name"])
    assert {"l_hip_yaw", "l_hip_roll", "l_hip_pitch"} <= set(feed["joints"])
    hip = [r for r in rows if r["branch"] == "l_hip" and "l_hip_yaw" in r["joints"]]
    assert hip
