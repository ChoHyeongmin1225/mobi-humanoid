"""params/robot.yaml 로드 테스트(단계 0 완료 기준)."""
import math

import pytest

from cad.params import ParamsError, TBDError, is_tbd, load

# 지금 TBD로 남은 항목(SPEC 12장). 하나를 정하거나 새로 TBD를 만들면 이 목록도 같이 고친다.
EXPECTED_TBD = {
    "phone.outline_with_case",       # SPEC v1.9: 1호기 케이스 실측 전
    "phone.mass_with_case",
    "phone.front_camera_offset",     # 앱 설정값(폰마다)
}                                    # project.name(Mobi, 사용자)과 safety.fall.after_reflex·lift_inhibit(단계 4-1)은 v0.19에서 정해졌다

# SPEC 4장 블록 키 → 저장소 키(SPEC v1.12 주석 '키 이름은 저장소 v0.11을 따른다'). 값은 그대로 대조한다.
SPEC_KEYS = {
    "neck.gaze.vel_max_deg_s": "neck.gaze.v_max_dps",
    "neck.gaze.acc_max_deg_s2": "neck.gaze.a_max_dps2",
    "poses.sit_deep": "stage21_poses.sit_deep",
    "poses.shutdown": "safety.shutdown_pose",
    "safety.fall.detect_tilt": "safety.fall.detect_deg",
    "safety.fall.reflex_speed": "safety.fall.speed",
    "foot.heel_notch": "foot_parts.heel_notch",        # SPEC v1.14 4장 주석(저장소 v0.13 키)
}

# SPEC 4장 블록과 일부러 다르게 둔 값(경로: 이유). 단계에서 값을 바꾸면 여기와 보고서에 적는다.
SPEC_DEVIATIONS = {
    "leg.axis_offsets": "SPEC은 TBD — 단계 2.1 E에서 CAD 프레임으로 잼(사용자 지시). tests/test_ik.py가 CAD와 대조",
    "poses.squat": "SPEC v1.12은 TBD(3.7에서 다시 찾음) — 3.7에서 SPEC의 조건(감시 막음 0, ±2° 9자세 막힘 0)을 넘는 것 가운데 둘째로 낮은 값"
                   "(가장 낮은 발목 −34°는 균형 고관절 여유가 3.2°뿐 — docs/DECISIONS.md 스스로 정한 것 32)",
    "poses.sit_deep": "SPEC v1.12은 TBD — 3.7에서 SPEC 방법(감시가 막지 않는 가장 낮은 자세)으로 찾은 값(stage21_poses.sit_deep)",
    "safety.fall.rules": "같은 규칙을 저장소는 관절 목표로 적는다(safety.fall.reflex: 앞 current_side·−50, 뒤 0·+20, 옆 up_side·0)",
    "project.name": "SPEC은 TBD — 사용자 2026-11-25 'Mobi'(BLE 광고 이름의 프로젝트명)",
    "safety.fall.after_reflex": "SPEC은 TBD(단계 4-1에서 정함) — 펌웨어로 돌린 넘어짐 344번으로 정한 값(v0.19, docs/DECISIONS.md 스스로 정한 것 126 · 사용자 2026-11-25 '옮겨')",
    "safety.fall.lift_inhibit": "SPEC은 TBD(단계 4-1에서 정함) — 넘어짐 344번의 기우는 각속도와 들어 올림 16번으로 정한 값(v0.19, 126)",
    "foot.heel_notch.inner_to": "같은 자리를 저장소는 수로 적는다(foot_parts.heel_notch.y_out 19.5 = 롤 축에서 바깥으로 19.5)",
    "foot.heel_notch.pad_trim": "저장소는 depth − foot_parts.pad_inset(4.5 − 3.0 = 1.5)으로 계산한다(cad/parts/leg.py _heel_notch, 테스트가 대조)",
}   # v0.8: 골반 아래 32.5·요 차 24는 SPEC v1.4가 받아들여 더는 예외가 아니다. v0.9(SPEC v1.9): 질량 상한 1,465·2,674는
    #   SPEC이 받아들여 더는 예외가 아니다


@pytest.fixture(scope="module")
def P():
    return load()


def _ver(v) -> tuple:
    """판 번호 → 수 묶음('0.10' → (0, 10)). params는 문자열로 둔다(YAML 수 0.10은 0.1)."""
    return tuple(int(x) for x in str(v).split("."))


def test_loads_with_required_sections(P):
    for key in ("servo", "phone", "dummy_phone", "head", "neck", "torso", "arm", "leg", "foot",
                "mass_budget_g", "print", "grades"):
        assert key in P
    assert _ver(P.version) >= (0, 3)


def test_spec_values_unchanged(P):
    """SPEC v1 4장 YAML 값이 그대로인지(0.3에서 더하기만 했다)."""
    assert P.servo.body == (28.5, 46.5, 34.0)
    assert P.servo.mass == 57.2
    assert P.servo.stall_torque_nm[11.1] == 1.4
    assert P.phone.s23_ultra.size == (163.4, 78.1, 8.9) and P.phone.s23_ultra.mass == 234
    assert P.phone.s23_ultra.corner_radius == 1.5
    assert P.phone.envelope_max == (175, 85, 16) and P.phone.envelope_min == (145, 65, 8) and P.phone.mass_max == 280   # v1.9
    assert P.head.plate_d_max == 64 and P.head.rest_height_range == (31, 44) and P.head.pull_off_min_n == 10
    assert P.battery.cell.startswith("Molicel") and P.torso.controller.owned is True
    assert P.torso.size == (108.8, 74.5, 101)                                    # v1.3(단계 2 결과)
    assert (P.leg.thigh, P.leg.shin, P.leg.ankle_pitch_height) == (61, 72, 40)   # v0.6 단계 2(SPEC_DEVIATIONS)
    assert P.foot.size == (100, 60)
    assert P.print.bed == (240, 190, 200)
    assert P.print.fit_clearance == 0.25


def test_tbd_list(P):
    assert set(P.tbd_paths()) == EXPECTED_TBD


def test_tbd_cannot_be_used_as_number(P):
    r = P.phone.outline_with_case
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
    assert grades["head.plate_d_max"] == "확정"      # v1.9 5장
    assert grades["head_parts.ring.od"] == "초기값"   # 3.6 초안: 제품 자료를 못 받아 자리값(SPEC v1.9 지시)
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
    struct, head_extra, head_parts = 1385, 15, 45      # SPEC v1.10 4장 글: 구조(3.4 답) + 머리 +15, 머리 부품 예산 45
    assert b.non_servo_max == struct + head_extra + b.assembly_margin + b.exterior and b.exterior == 0
    assert b.head == P.phone.mass_max + head_parts and P.head.mass_max == b.head and P.head.rear_cover is False
    assert b.servos == pytest.approx(16 * P.servo.mass + 2 * P.actuators.XC430.mass + 2 * P.servo_xm430.mass, abs=0.5)  # v1.9 R3


def test_head_fits_bed_and_phone(P):
    """v1.9 MagSafe 받침: 받침판 지름 ≤ 64, 더미 폰(가장 큰 폰)이 베드에 들어간다, 받침 높이 범위가 대상 폰 폭 범위를 덮는다."""
    bed_x, bed_y, _ = P.print.bed
    assert P.head_parts.plate_d <= P.head.plate_d_max
    l_, w_, _ = P.dummy_phone.envelope
    assert max(l_, w_) <= max(bed_x, bed_y) and min(l_, w_) <= min(bed_x, bed_y)
    lo, hi = P.head.rest_height_range
    assert lo <= P.phone.envelope_min[1] / 2 and P.phone.envelope_max[1] / 2 <= hi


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
    block = re.search(r"```yaml\n(.*?)```", text, re.S).group(1)
    spec = yaml.safe_load(block)
    spec["version"] = re.search(r"^version: *([0-9.]+)", block, re.M).group(1)     # 0.10이 0.1로 읽히지 않게 글자 그대로
    return spec


def _node(root, path):
    node = root
    for k in path.split("."):
        if k not in node:
            return None
        node = node[k]
    return node


def _diff(spec, ours, path="", root=None):
    """SPEC 블록의 모든 끝값이 params에 같은 값으로 있는지(키 이름이 다른 것은 SPEC_KEYS로). 다른 경로 목록."""
    root = ours if root is None else root
    out = []
    for k, v in spec.items():
        p = f"{path}.{k}" if path else str(k)
        if k not in ours:
            alias = _node(root, SPEC_KEYS[p]) if p in SPEC_KEYS else None
            if alias is None:
                out.append(f"{p}: params에 없음")
            elif isinstance(v, dict):
                out += _diff(v, alias, p, root)
            elif isinstance(v, str) and v.strip().upper() == "TBD":
                if not is_tbd(alias):
                    out.append(f"{p}: SPEC은 TBD")
            elif (tuple(v) != tuple(alias)) if isinstance(v, list) else (v != alias):
                out.append(f"{p}: {v} ≠ {alias}")
        elif isinstance(v, dict):
            out += _diff(v, ours[k], p, root)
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
    assert _ver(spec["version"]) <= _ver(P.version)
    all_diffs = _diff({k: v for k, v in spec.items() if k != "version"}, P)
    diffs = [d for d in all_diffs if d.split(":")[0] not in SPEC_DEVIATIONS]
    assert not diffs, "\n".join(diffs)
    stale = [k for k in SPEC_DEVIATIONS if not any(d.split(":")[0] == k for d in all_diffs)]
    assert not stale, f"SPEC과 같아져 예외 목록에서 지울 것: {stale}"


def test_v014_same_values_in_repo_keys(P):
    """SPEC v1.14 4장: foot.heel_notch(inner_to·pad_trim)와 저장소 foot_parts.heel_notch가 같은 값, 허용 응력 두 곳이 같은 값."""
    spec = _spec_block()
    hn, sp = P.foot_parts.heel_notch, spec["foot"]["heel_notch"]
    assert float(hn.depth) == float(sp["depth"])
    assert str(sp["inner_to"]) == f"roll_axis_plus_{float(hn.y_out):g}"
    assert math.isclose(float(hn.depth) - float(P.foot_parts.pad_inset), float(sp["pad_trim"]))
    al, sc = P.safety.stop_load.allowable_mpa, P.stop_check.allow_mpa
    assert float(al.interlayer) == float(sc.interlayer) and float(al.inlayer) == float(sc.inlayer)
    assert float(P.leg.ankle_dorsi_stop) < float(P.joint_ranges.l_ankle_pitch[0])
