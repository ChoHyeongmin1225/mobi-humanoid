"""v2 CAD(단계 D 초안): 서보 겉모양이 제조사 치수와 맞고, 몸통 안에 서보 다섯 · 배터리 · 보드가 겹치지 않고 들어가고, 혼만 밖으로 나온다."""
import numpy as np
import pytest

from cad import ROOT
from cad.v2 import hd1910 as sv
from cad.v2 import torso
from cad.v2.params import load

P = load()
PRINTER = (240.0, 190.0, 200.0)           # 큐비콘 싱글플러스 출력 크기(SPEC 2장)


def test_params_have_a_grade_for_every_value():
    assert P.version.startswith("2.") and P.servo.model == "HD-1910-C001"
    assert set(P.grades.values()) <= {"확정", "제안", "초기값", "TBD"}


def test_servo_envelope_matches_the_drawing():
    S = P.servo
    bb = sv.envelope(S).bounding_box()
    assert np.allclose((bb.size.X, bb.size.Y, bb.size.Z), (20.0, 34.0, 29.0))
    assert np.isclose(bb.max.Y, S.axis_from_end) and np.isclose(bb.min.Y, S.axis_from_end - 34.0)
    pts = np.array(sv.mount_points(S, 1))
    assert np.allclose(np.ptp(pts, axis=0), (16.0, 30.0, 0.0)) and np.allclose(pts[:, 2], 11.5)
    assert len(sv.horn_points(S)) == 8


def test_servo_envelope_matches_the_manufacturer_step():
    path = ROOT / "vendor" / "feetech" / "HD-1910-C001.step"
    if not path.exists():
        pytest.skip("제조사 STEP 없음 — python -m cad.vendor fetch")
    from build123d import import_step
    bb = import_step(str(path)).bounding_box().size
    dims = sorted((bb.X, bb.Y, bb.Z))
    assert abs(dims[0] - 20.0) < 0.2 and abs(dims[2] - 34.0) < 0.2
    assert 29.0 - 0.2 < dims[1] < 30.5            # 혼에서 혼까지 29 + 혼 나사 머리


def test_everything_fits_inside_the_trunk_without_overlap():
    rows = torso.check(P)
    assert len(rows) == 49                                    # 안에 드는 것 일곱끼리 21쌍 + 출력 부품 넷과 28쌍
    assert max(rows.values()) < 1e-3, {k: v for k, v in rows.items() if v >= 1e-3}
    T = P.trunk
    lo, hi = np.array([-T.d / 2, -T.w / 2, 0.0]), np.array([T.d / 2, T.w / 2, T.h])
    for name, solid in torso.contents(P).items():
        bb = solid.bounding_box()
        if name in ("battery", "controller"):
            assert np.all(np.array([bb.min.X, bb.min.Y, bb.min.Z]) > lo) and np.all(np.array([bb.max.X, bb.max.Y, bb.max.Z]) < hi), name


def test_only_the_horns_stick_out():
    """서보 몸체는 몸통 안에 있고 출력 혼만 벽 밖으로 나온다(0.3 mm 이상 — 혼에 붙는 부품이 벽에 닿지 않게)."""
    S, T = P.servo, P.trunk
    lo, hi = np.array([-T.d / 2, -T.w / 2, 0.0]), np.array([T.d / 2, T.w / 2, T.h])
    frames = torso.servo_frames(P)
    assert sorted(frames) == ["l_hip_yaw", "l_shoulder", "neck_pan", "r_hip_yaw", "r_shoulder"]
    for name, fr in frames.items():
        out = np.array(sv.vec(fr.z_dir))
        tip = sv.to_world(fr, (0, 0, S.body[2] / 2 + S.horn_t))
        k = int(np.argmax(np.abs(out)))
        beyond = (tip[k] - hi[k]) if out[k] > 0 else (lo[k] - tip[k])
        assert 0.3 <= beyond <= 1.5, (name, beyond)
        for corner in ((sx * S.body[0] / 2, sy, sz * S.body[2] / 2) for sx in (-1, 1) for sy in (S.axis_from_end, S.axis_from_end - S.body[1]) for sz in (-1, 1)):
            w = sv.to_world(fr, corner)
            assert np.all(w > lo - 1e-9) and np.all(w < hi + 1e-9), (name, w)


def test_controller_stack_reaches_the_jack_hole_and_leaves_room_for_plugs():
    """보드 묶음(UNO Q + 구동 보드): 충전 잭이 있는 변은 뒷벽에 붙고, 단자 변과 왼쪽 벽 사이에는 플러그 자리가 있다(납땜 없이 꽂기만 한다)."""
    T, R, C = P.trunk, P.print, P.controller
    c = torso.stack_box(P)
    assert abs(c["x0"] - (-T.d / 2 + R.wall)) <= 0.5            # 뒷벽 안쪽에 붙는다
    assert c["x1"] < T.d / 2 - R.wall                           # 앞벽 안쪽에 들어간다
    assert (T.w / 2 - R.wall) - c["y1"] >= 15.0                 # 단자 변 ~ 왼쪽 벽: 플러그 + 케이블
    assert c["y0"] > -(T.w / 2 - R.wall)
    servos = torso.servo_frames(P)
    top = min(sv.to_world(servos[n], (0, 0, 0))[2] for n in ("l_shoulder", "r_shoulder")) - P.servo.body[0] / 2
    assert c["z1"] <= top                                       # 어깨 서보 아래
    assert c["z0"] >= T.tray_z + T.tray_t + P.battery.pack[2]   # 배터리 팩 위


def test_parts_fit_the_printer():
    for name, solid in torso.parts(P).items():
        bb = solid.bounding_box().size
        assert bb.X < PRINTER[0] and bb.Y < PRINTER[1] and bb.Z < PRINTER[2], name
        assert solid.volume > 1000.0


def test_sim_model_json_is_up_to_date_with_the_cad():
    """software/sim/v2/model_cad.json(학습이 쓰는 설계 모델 'D')은 CAD에서 다시 뽑은 값과 같다 — CAD나 params를 바꾸면 python -m cad.v2.sim_export."""
    import json
    from cad.v2 import sim_export
    stored = json.loads(sim_export.OUT.read_text(encoding="utf-8"))
    lim = {j: tuple(v) for j, v in stored["leg_limits_deg"].items()}
    fresh = sim_export.build(P, limits=lim)
    assert [l["name"] for l in fresh["links"]] == [l["name"] for l in stored["links"]]
    assert abs(fresh["total_mass"] - stored["total_mass"]) < 1e-6
    for a, b in zip(fresh["links"], stored["links"]):
        assert np.allclose(a["inertial"]["com"], b["inertial"]["com"], atol=1e-7), a["name"]
        assert np.allclose(a.get("anchor", [0, 0, 0]), b.get("anchor", [0, 0, 0]), atol=1e-9), a["name"]
    assert 1.05 < stored["total_mass"] < 1.35 and len(stored["links"]) == 21
