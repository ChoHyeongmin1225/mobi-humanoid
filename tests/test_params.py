"""params/robot.yaml 로드 테스트(단계 0 완료 기준)."""
import math

import pytest

from cad.params import ParamsError, TBDError, is_tbd, load

# 지금 TBD로 남은 항목(SPEC 12장). 하나를 정하거나 새로 TBD를 만들면 이 목록도 같이 고친다.
EXPECTED_TBD = {
    "project.name",
    "phone.camera.position",
    "head.qi_pocket",
}

# SPEC 4장 블록과 일부러 다르게 둔 값(경로: 이유). 단계에서 값을 바꾸면 여기와 보고서에 적는다.
SPEC_DEVIATIONS = {
    "leg.pelvis_to_hip_pitch": "30.5 → 32.5(v0.7 단계 2.1): 고관절 롤 바깥에서 요 링크 윗판–허벅지 바깥 원판 틈이 45°에서 "
                               "0.8 mm, 49°에서 닿아 정지턱 50°를 둘 수 없었다 → 45° 2.8 mm, 50° 1.8 mm. 키 434.9 ≤ 435",
    "leg.axis_offsets": "SPEC은 TBD — 단계 2.1 E에서 CAD 프레임으로 잼(사용자 지시). tests/test_ik.py가 CAD와 대조",
    "self_collision.yaw_diff_max": "30 → 24(v0.7): 발끝 안쪽 33°에서 두 발이 닿음(35° 전) → v1.3 답 4 규칙대로 줄임. "
                                   "실제 5 mm 거리는 26°, 감시가 24°에서 막는다",
}


@pytest.fixture(scope="module")
def P():
    return load()


def test_loads_with_required_sections(P):
    for key in ("servo", "phone", "dummy_phone", "head", "neck", "torso", "arm", "leg", "foot",
                "mass_budget_g", "print", "grades"):
        assert key in P
    assert P.version >= 0.3


def test_spec_values_unchanged(P):
    """SPEC v1 4장 YAML 값이 그대로인지(0.3에서 더하기만 했다)."""
    assert P.servo.body == (28.5, 46.5, 34.0)
    assert P.servo.mass == 57.2
    assert P.servo.stall_torque_nm[11.1] == 1.4
    assert P.phone.size == (163.4, 78.1, 8.9)
    assert P.phone.mass == 234
    assert (P.head.width, P.head.height) == (182.6, 92)                         # v1.3 확정
    assert P.head.magnet.d == 6 and P.head.magnet.pairs == 2 and P.head.magnet.where == "top_corners"
    assert P.phone.corner_radius == 1.5 and P.phone.camera.bump == 1.8
    assert P.battery.cell.startswith("Molicel") and P.torso.controller.owned is True
    assert P.torso.size == (108.8, 74.5, 101)                                    # v1.3(단계 2 결과)
    assert (P.leg.thigh, P.leg.shin, P.leg.ankle_pitch_height) == (61, 72, 40)   # v0.6 단계 2(SPEC_DEVIATIONS)
    assert P.foot.size == (100, 60)
    assert P.print.bed == (240, 190, 200)
    assert P.print.fit_clearance == 0.25


def test_tbd_list(P):
    assert set(P.tbd_paths()) == EXPECTED_TBD


def test_tbd_cannot_be_used_as_number(P):
    r = P.phone.camera.position
    assert is_tbd(r)
    with pytest.raises(TBDError):
        float(r)
    with pytest.raises(TBDError):
        _ = r + 1
    with pytest.raises(TBDError):
        bool(r)


def test_read_only(P):
    with pytest.raises(TypeError):
        P.head["width"] = 180
    with pytest.raises(TypeError):
        P.head.width = 180


def test_missing_key_message(P):
    with pytest.raises(AttributeError, match="head.no_such_key"):
        _ = P.head.no_such_key


def test_every_value_has_valid_grade(P):
    grades = {}
    for path, v in P.leaves():
        g = P.grade(path)
        assert g in ("확정", "제안", "초기값", "TBD"), path
        assert (g == "TBD") == is_tbd(v), path
        grades[path] = g
    assert grades["servo.geometry.horn.d"] == "확정"
    assert grades["head.width"] == "확정"            # v1.3
    assert grades["head.magnet.d"] == "확정"  # 5장 확정(SPEC v1.1)
    assert grades["dummy_phone.lid_t"] == "제안"


def test_numbers_are_finite(P):
    for path, v in P.leaves():
        vals = v if isinstance(v, tuple) else (v,)
        for x in vals:
            if isinstance(x, float):
                assert math.isfinite(x), path


def test_bad_grade_rejected(tmp_path, P):
    text = P.file.read_text(encoding="utf-8").replace("  neck: 초기값", "  neck: 아마도")
    f = tmp_path / "robot.yaml"
    f.write_text(text, encoding="utf-8")
    with pytest.raises(ParamsError, match="등급이 아닙니다"):
        load(f)


def test_tbd_must_be_graded_tbd(tmp_path, P):
    import re
    text = re.sub(r"neck:\n  height: [0-9.]+", "neck:\n  height: TBD", P.file.read_text(encoding="utf-8"))
    f = tmp_path / "robot.yaml"
    f.write_text(text, encoding="utf-8")
    with pytest.raises(ParamsError, match="neck.height"):
        load(f)


# ---- SPEC 숫자끼리 맞는지(단계 0에서 볼 수 있는 것만) ----

def test_mass_budget(P):
    b = P.mass_budget_g
    total = b.servos + b.head + b.battery + b.electronics_cables + b.other_prints
    assert total <= b.total_max
    assert b.servos == pytest.approx(20 * P.servo.mass, abs=0.5)  # SPEC 2장: XL430 20개


def test_head_fits_bed_and_phone(P):
    bed_x, bed_y, _ = P.print.bed
    assert max(P.head.width, P.head.height) <= max(bed_x, bed_y)
    assert min(P.head.width, P.head.height) <= min(bed_x, bed_y)
    length, width, _ = P.phone.size
    assert (P.head.width - length) / 2 >= P.head.border_min
    assert (P.head.height - width) / 2 >= P.head.border_min


def test_servo_geometry_consistent(P):
    g = P.servo.geometry
    W, H, D = P.servo.body
    assert 0 < g.axis_to_top < H
    assert g.horn.face_z > D / 2 and g.idler.face_z < -D / 2
    assert g.horn.hub_top_z > g.horn.face_z and g.idler.cap_top_z < g.idler.face_z
    assert g.disc_pocket.d > g.horn.d
    assert g.mount_holes.depth > 0


def test_dummy_phone_walls_follow_print_rules(P):
    d, pr = P.dummy_phone, P.print
    assert d.wall >= pr.min_wall_structural
    assert d.face >= pr.min_wall_shell and d.lid_t >= pr.min_wall_shell and d.rib >= pr.min_wall_shell


def _spec_block():
    import re

    import yaml

    from cad import ROOT

    text = (ROOT / "SPEC.md").read_text(encoding="utf-8")
    return yaml.safe_load(re.search(r"```yaml\n(.*?)```", text, re.S).group(1))


def _diff(spec, ours, path=""):
    """SPEC 블록의 모든 끝값이 params에 같은 값으로 있는지. 다른 경로 목록."""
    out = []
    for k, v in spec.items():
        p = f"{path}.{k}" if path else str(k)
        if k not in ours:
            out.append(f"{p}: params에 없음")
        elif isinstance(v, dict):
            out += _diff(v, ours[k], p)
        elif isinstance(v, str) and v.strip().upper() == "TBD":
            if not is_tbd(ours[k]):
                out.append(f"{p}: SPEC은 TBD")
        elif isinstance(v, list):
            if tuple(v) != tuple(ours[k]):
                out.append(f"{p}: {v} ≠ {ours[k]}")
        elif v != ours[k]:
            out.append(f"{p}: {v} ≠ {ours[k]}")
    return out


def test_spec_section4_block_is_merged(P):
    """params = SPEC 4장 블록 + 저장소가 더한 값. SPEC 값과 다른 곳은 SPEC_DEVIATIONS에 이유와 함께만."""
    spec = _spec_block()
    assert spec["version"] <= P.version
    diffs = [d for d in _diff({k: v for k, v in spec.items() if k != "version"}, P)
             if d.split(":")[0] not in SPEC_DEVIATIONS]
    assert not diffs, "\n".join(diffs)
