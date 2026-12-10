"""v2 본 학습(단계 E)의 산출물: 보드에 올리는 정책(software/sim/v2/policy)과 그것을 CPU에서 걷게 하는 물리(sim.v2.cpu_walk).

학습 환경(.venv-rl · GPU)을 쓰지 않는다 — 내보낸 가중치(policy.npz)와 설명(policy.json), 설계 환경의 MuJoCo만 쓴다.
"""
import json
from pathlib import Path

import numpy as np
import pytest

from sim.v2 import skeleton as sk

POLICY = Path(sk.HERE) / "policy"
pytestmark = pytest.mark.skipif(not (POLICY / "policy.json").exists() or not sk.CAD_JSON.exists(), reason="내보낸 정책이 없다(python -m sim.v2.export)")


def spec() -> dict:
    return json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))


def test_policy_description_matches_the_robot():
    """정책 설명(policy.json): 관측 칸 · 관절 순서 · 서기 자세가 지금 모델과 맞고, 내보낼 때의 대조(행동 · 관측 · 서보 목표)가 한도 안이다."""
    S = spec()
    z = np.load(POLICY / "policy.npz")
    assert [n for _k, n in S["obs"]] == [3, 3, 20, 20, 12, 3, 8] and z["mean"].shape[0] == 69
    lks = sk.links("D", sk.sizing(S["plant"]["sizing_profile"]))
    assert sorted(S["joints"]) == sorted(sk.joints(lks)) and len(S["action_joints"]) == 12 and len(S["gesture_joints"]) == 8
    assert all(j.split("_", 1)[-1] in sk.LEG for j in S["action_joints"])                       # 정책은 다리만 움직인다
    assert set(S["action_joints"]) | set(S["gesture_joints"]) == set(S["joints"])
    st = sk.stand(lks, sk.sizing(S["plant"]["sizing_profile"]))
    for j, x in zip(S["joints"], S["default_pose"]):
        assert abs(x - st["joint_pos"].get(j, 0.0)) < 1e-3, j                                    # 서기 자세 = 모델의 서기 자세(형상이 바뀌면 다시 학습 · 내보내기)
    C = S["check"]
    assert C["action"] < 1e-4 and C["obs"] < 1e-4 and C["target"] < 1e-4 and C["action_gpu"] < 5e-3
    assert S["policy_hz"] == 50 and S["plant"]["decimation"] * S["plant"]["physics_dt"] == pytest.approx(1 / 50)
    assert S["trained_with"]["imu"]["tilt_deg"] >= 2.0                                           # IMU가 기울어 달린 것을 겪으며 배운 정책이다


@pytest.mark.slow
def test_exported_policy_walks_on_cpu():
    """내보낸 정책이 보드와 같은 계산(numpy)만으로, 학습 환경과 다른 물리 구현(CPU MuJoCo)에서 걷는다: 서기 · 앞으로 · 돌기 · 몸짓 · 느린 서보 · 기운 IMU."""
    from sim.v2.cpu_walk import walk
    r = walk(POLICY, (0.0, 0.0, 0.0), seconds=6.0)
    assert not r["fell"] and abs(r["vx"]) < 0.02 and r["tilt_max_deg"] < 3.0                    # 서 있으라면 가만히 선다
    r = walk(POLICY, (0.2, 0.0, 0.0), seconds=8.0)
    assert not r["fell"] and 0.14 < r["vx"] < 0.24 and abs(r["vy"]) < 0.04, r
    r = walk(POLICY, (0.0, 0.0, 0.8), seconds=8.0)
    assert not r["fell"] and 0.6 < r["wz"] < 1.0, r
    r = walk(POLICY, (0.2, 0.0, 0.0), seconds=8.0, gesture=True)                                 # 팔 · 목이 범위 전체로 움직이는 동안
    assert not r["fell"] and r["vx"] > 0.12, r
    r = walk(POLICY, (0.2, 0.0, 0.0), seconds=8.0, lag=7, load=1.2, volts=6.4)                   # 학습 범위의 나쁜 쪽 끝: 지연 35 ms · 마찰 1.2배 · 6.4 V
    assert not r["fell"] and r["vx"] > 0.12, r
    r = walk(POLICY, (0.2, 0.0, 0.0), seconds=8.0, imu_tilt_deg=(2.0, 2.0), push=0.2)            # IMU가 2°씩 기울어 달렸고 옆에서 민다
    assert not r["fell"], r


def test_report_is_rendered_from_the_summary():
    """보고서 md는 틀(walk_report_text.md)과 요약 파일에서 만든 것 그대로다 — 손으로 고치지 않는다(`python -m sim.v2.walk_report write`). 고른 정책 = 내보낸 정책."""
    import re

    from sim.v2 import walk_report as wr
    S = json.loads((wr.DOC / "summary.json").read_text(encoding="utf-8"))
    text = wr.TEXT.read_text(encoding="utf-8")
    for k, v in wr.fills(S).items():
        text = text.replace(f"@@{k}@@", v)
    assert not re.findall(r"@@[A-Z_0-9]+@@", text)
    assert text == (wr.DOC.parent / "v2_walk.md").read_text(encoding="utf-8")
    assert S["main"]["picked"] == S["policy"]["run"]                 # 단계 E 보고서는 12-10의 기록 — 지금 보드의 정책은 v2_robust 보고서(아래 시험)
    assert all(c["all"] for c in S["main"]["runs"] if c["run"] == S["main"]["picked"]) and S["policy"]["cpu"]["pass"]


def test_robust_report_describes_the_board_policy():
    """견고성 보고서(v2_robust.md)는 틀과 요약에서 만든 것 그대로이고, 거기서 고른 정책이 지금 보드에 올린 정책이다(`python -m sim.v2.robust_report` → `write`)."""
    import re

    from sim.v2 import robust_report as rr
    S = json.loads((rr.DOC / "summary.json").read_text(encoding="utf-8"))
    text = rr.TEXT.read_text(encoding="utf-8")
    for k, v in rr.fills(S).items():
        text = text.replace(f"@@{k}@@", v)
    assert not re.findall(r"@@[A-Z_0-9]+@@", text)
    assert "(아직 없음)" not in text, "다시 학습한 결과가 아직 보고서에 없다"
    assert text == rr.OUT.read_text(encoding="utf-8")
    assert S["main"]["picked"] == S["policy"]["run"] == spec()["run"]
    assert all(c["all"] for c in S["main"]["runs"] if c["run"] == S["main"]["picked"]) and S["policy"]["cpu"]["pass"]
    assert S["firmware"]["now"]["policy"] == spec()["run"], "펌웨어 시험의 값이 다른 정책의 것 — python -m sim.v2.fw.record"
    assert S["firmware"]["now"] == json.loads((rr.DOC / "firmware.json").read_text(encoding="utf-8")), "요약이 낡았다 — python -m sim.v2.robust_report"
