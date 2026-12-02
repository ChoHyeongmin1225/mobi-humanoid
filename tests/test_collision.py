"""단계 2.1 A: 자기 충돌 감시 모델(sim/collision/obb.yaml) — 생성 파일이 지금 MJCF와 맞는지, 기준 구현이 시험 사례와
같은 판정을 내는지, 꼭 써야 하는 자세를 막지 않는지."""
import hashlib

import pytest
import yaml

from cad import ROOT
from cad.params import load
from sim.collision import build as bd
from sim.collision.monitor import Monitor

OBB = ROOT / "software" / "sim" / "collision" / "obb.yaml"
CASES = ROOT / "software" / "sim" / "collision" / "cases.yaml"


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def mon():
    return Monitor(OBB)


def test_obb_matches_current_mjcf():
    """obb.yaml은 sim/mjcf/robot_stage2.xml에서 만든다(형상이 바뀌면 python -m sim.collision.build)."""
    Y = yaml.safe_load(open(OBB, encoding="utf-8"))
    assert Y["source"]["sha256"] == hashlib.sha256(bd.XML.read_bytes()).hexdigest()
    # 단계 3 보행 명령(꼭 써야 하는 동작)도 같은 파일에서 만든 것이어야 한다(python -m sim.stage3.gate --gait-poses)
    if bd.GAIT.exists():
        assert Y["source"].get("gait_sha256") == hashlib.sha256(bd.GAIT.read_bytes()).hexdigest()


def test_margins_follow_rule(P, mon):
    """여유는 기본 5 mm, 쌍마다 줄여도 3 mm 이상(SPEC 6장)."""
    m = [mg for _, _, mg in mon.pairs]
    assert min(m) >= P.collision_build.margin_min_mm
    assert max(m) <= P.self_collision.margin_mm


def test_cases_reproduced(mon):
    """기준 구현(obb.yaml만 읽음)이 빌드할 때 낸 판정과 같다 — 단계 4 C 헤더도 이 사례로 시험한다."""
    cases = yaml.safe_load(open(CASES, encoding="utf-8"))
    bad = [c["name"] for c in cases if bool(mon.check(c["pose"])) != c["blocked"]]
    assert not bad, bad


def test_needed_poses_pass(P, mon):
    """꼭 써야 하는 자세(이름 붙인 것 + 보행 격자)는 막지 않는다."""
    blocked = {n: mon.check(a) for n, a in bd.needed_poses(P).items()}
    assert not {n: b for n, b in blocked.items() if b}


def test_contact_poses_blocked(P, mon):
    """MJCF에서 닿는 자세는 막는다(단계 2 자세 중 닿는 것)."""
    for n in ("squat_deep", "turn_inward", "turn_outward", "hug"):
        assert mon.check(bd.named_pose(P, n)), n
