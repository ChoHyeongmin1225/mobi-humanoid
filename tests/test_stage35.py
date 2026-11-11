"""단계 3.5·3.6(SPEC v1.9) — 앞뒤 추정 유지 규칙, 외장·머리 초안 값."""
import math

import numpy as np
import pytest

from cad.params import load


class _FakeSim:
    """ComX가 읽는 것만(질량·관절 이름·관절 각)."""

    class _M:
        body_subtreemass = np.array([0.0, 2.6])

    def __init__(self):
        self.m = self._M()
        self.joints = ["l_ankle_pitch", "r_ankle_pitch"]

    def joint_angles(self):
        return np.zeros(2)

    def imu(self):
        return 0.0, 0.0, 0.0


def _cx(P):
    from sim.stage3.scenarios import ComX
    cx = ComX(P, _FakeSim(), on=True)
    cx.src = "load"
    return cx


def test_estimator_holds_and_skips_limit_timer():
    """SPEC v1.9 10장: 제자리 회전·한 발 서기 동안 추정을 멈추고 값을 유지, '한계 3초'는 걷기·서기에서만 센다."""
    P = load()
    cx = _cx(P)
    kp = np.full(2, 5.0)
    cmd = np.full(2, 20.0)                      # 큰 하중 → 한계까지 간다
    ff = np.zeros(2)
    dt = 1.0 / P.stage3.policy_hz
    for _ in range(int(60 / dt)):
        cx.update(_FakeSim(), kp, cmd, ff, dt)
    assert abs(cx.b) == pytest.approx(cx.max)
    b, t, ev = cx.b, cx.at_limit_s, cx.events
    cx.hold = True
    for _ in range(int(10 / dt)):
        assert cx.update(_FakeSim(), kp, -cmd, ff, dt) == b     # 반대 하중이어도 값 그대로
    assert (cx.at_limit_s, cx.events) == (t, ev)                # 한계 시간도 세지 않음
    cx.hold = False
    for _ in range(int(30 / dt)):                               # 풀면 다시 적분(거른 오차가 뒤집힐 시간)
        cx.update(_FakeSim(), kp, -cmd, ff, dt)
    assert abs(cx.b - b) > cx.max


def test_turn_in_place_flag():
    from sim.stage3 import gait
    P = load()
    dt = 1.0 / P.stage3.policy_hz
    turn = gait.trajectory(P, gait.plan(P, 6, wz_deg=12.0), dt)
    fwd = gait.trajectory(P, gait.plan(P, 6, vx=0.1), dt)
    side = gait.trajectory(P, gait.plan(P, 6, vy=0.04), dt)
    arc = gait.trajectory(P, gait.plan(P, 6, vx=0.1, wz_deg=5.0), dt)
    assert turn["turn_in_place"] and not fwd["turn_in_place"] and not side["turn_in_place"] and not arc["turn_in_place"]


def test_single_leg_holds_estimator(monkeypatch):
    """한 발 서기 동작(옮기기~돌아오기) 동안 ComX.hold가 켜지고 끝나면 꺼진다."""
    from sim.stage3 import scenarios as sc
    seen = []
    orig = sc.ComX.update

    def spy(self, *a, **k):
        seen.append(self.hold)
        return orig(self, *a, **k)
    monkeypatch.setattr(sc.ComX, "update", spy)
    P = load()
    sim, ok, _ = sc.single_leg(P, "xmc", "r", phases=[(0.2, "shift"), (0.2, "hold"), (0.2, "back"), (0.2, "rest")])
    assert seen and any(seen) and not seen[-1]
    assert sim._cx.hold is False


# ---------------------------------------------------------------- 3.5·3.6 초안 형상 규칙(SPEC v1.9 5장·8장)
@pytest.fixture(scope="module")
def PA():
    from cad.assemblies import robot as rb
    P = load()
    return P, rb.assembly(P)


def test_shoulder_cap_vents_meet_open_fraction(PA):
    """어깨 캡 윗면은 서보 윗면 위 1.0 mm(2 mm 띄움이 아님)라 통풍 홈이 서보 윗면의 exterior.servo_vent_open_frac 이상."""
    from cad.parts import covers as cv
    from cad.parts import torso
    from cad.parts.servo_mount import body_prim
    P, A = PA
    lo, hi = body_prim(P, A["mounts"]["l_shoulder_pitch"]).bounds()
    sc, g = P.covers.shoulder_cap, P.stop_check.servo_gap_min
    y0 = torso.layout(P, A["frames"])["hw"]
    y1 = cv.bbox(A["parts"], "l_shoulder")[0][1] - g - sc.end_in
    n = int((y1 - y0 - sc.vent_pitch) // sc.vent_pitch)
    ys0, ys1 = max(lo[1], y0), min(hi[1], y1)
    slots = [(y0 + sc.vent_pitch * (k + 1) - sc.vent_w / 2, y0 + sc.vent_pitch * (k + 1) + sc.vent_w / 2) for k in range(n)]
    open_y = sum(max(0.0, min(b, ys1) - max(a, ys0)) for a, b in slots)
    assert open_y / (ys1 - ys0) >= P.exterior.servo_vent_open_frac


def test_caps_stand_off_from_brackets(PA):
    """무릎·고관절 캡은 브래킷 앞판에서 exterior.cap_standoff(2 mm) 띄운다(사용자 답 3.5-1)."""
    from cad.parts import covers as cv
    from cad.parts.servo_mount import dims
    P, A = PA
    cov = {p.name: p for p in cv.parts(P, A["frames"], A["parts"])}
    _, _, _, _, b = dims(P)
    knee_x0 = cov["l_knee_cap"].add[0].bounds()[0][0]
    hip_x0 = cov["l_hip_cap"].add[0].bounds()[0][0]
    assert knee_x0 == pytest.approx(b + P.frame.plate + P.exterior.cap_standoff)
    assert hip_x0 == pytest.approx(P.servo.body[0] / 2 + P.frame.plate + P.exterior.cap_standoff)


def test_head_hides_behind_smallest_phone_and_height(PA):
    """받침판·뒤 덮개가 정면에서 가장 작은 폰 뒤에 숨고(여유 ≥ 0), 키가 SPEC 범위(410~435) 안 — 가장 작은·1호기·가장 큰 폰."""
    from cad import stage35
    from cad.parts import head as hd
    P, A = PA
    hid = stage35.hidden_check(P, A)
    for k in ("plate_top", "plate_bottom", "cover_top", "cover_bottom", "cover_side"):
        assert hid[k] >= 0, k
    lo, hi = P.head.rest_height_range
    for w in ("min", "case", "max"):
        assert lo <= hd.rest_height(P, w) <= hi
        h = hd.extent(P, A["frames"], A["mounts"], w)["top"] - A["frames"]["sole"]
        assert 410 <= h <= 435, (w, h)


def test_no_private_photo_in_committed_figures():
    """DARwIn-OP 사진(남의 사진)을 끼운 그림은 out/에만 — docs/reports에는 두지 않는다(SPEC v1.9 0장)."""
    from cad import ROOT, stage35
    assert "out" in stage35.PRIVATE.relative_to(ROOT).parts
    assert not [p for p in (ROOT / "docs").rglob("*") if "darwin" in p.name.lower()]


# ---------------------------------------------------------------- 3.5 다시: 덮개 밑그림(스켈레톤·덮개 여유)
def test_skeleton_parts_are_structure_only(PA):
    """스켈레톤 렌더: 외장(덮개·머리 뒤 덮개)과 몸통 속 부품을 빼고, 머리는 폰(1호기 어림)·받침판·아래 받침·틸트 브래킷까지, 눈 없음."""
    from cad import stage35_skeleton as sk
    P, A = PA
    parts = sk.skeleton_parts(P, A)
    kinds = {p.kind for p in parts}
    assert not kinds & set(sk.HIDDEN)
    names = {p.name for p in parts}
    assert {"head_mount", "head_rest", "head_tilt_bracket", "phone", "screen"} <= names
    assert not any(n.startswith("eye_") for n in names)
    ph = next(p for p in parts if p.name == "phone").solid.bounding_box()
    size = sorted((ph.size.X, ph.size.Y, ph.size.Z))
    assert size == pytest.approx(sorted(P.phone.render_outline), abs=0.05)
    assert sk.walk_pose(P) == {"l_shoulder_roll": P.arm.walk_shoulder_roll_out, "r_shoulder_roll": -P.arm.walk_shoulder_roll_out}


def test_skeleton_regions_split_cleanly(PA):
    """덮개 여유 부위: 몸체마다 부품이 있고, 같은 몸체를 나눈 부위(손/아래팔, 무릎/정강이, 발판/세움판)는 높이가 겹치지 않는다."""
    from cad import stage35_skeleton as sk
    P, A = PA
    m, d, names, body_of, gpts, rb_, regions, obst, lift = sk._setup(P, A)
    R = {r["key"]: r for r in regions}
    assert len(R) == len(sk.REGIONS)
    for r in regions:
        assert r["own"] and (r["hi"] > r["lo"]).all(), r["key"]
    for upper, lower in (("forearm", "hand"), ("knee", "shin"), ("foot_upright", "foot")):
        assert R[lower]["hi"][2] <= R[upper]["lo"][2] + P.stop_fillet.eps + 1e-6, (upper, lower)
    assert R["torso"]["hi"][1] < R["shoulder_body"]["hi"][1]          # 몸통 상자는 어깨 서보 받침을 뺀다
