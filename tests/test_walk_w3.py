"""보행 연구 W3 보고 코드: 요인 효과 계산(sim.walk.w3_report), 표·그림, 결과 보고서 페이지의 W3 단계."""
import json
import math
import re

import pytest

from sim import walk
from sim.walk import w3
from sim.walk import w3_report as W


def _policies(value, seeds=None):
    """조합 18개 × 씨앗 — value(option, foot, spacing, seed)가 'top' 값. seeds: {(o, f, s): 씨앗 수}(기본 2)."""
    P = {}
    for o in W.OPTIONS:
        for f in W.FEET:
            for s in W.SPACINGS:
                for k in range(1, (seeds or {}).get((o, f, s), 2) + 1):
                    P[f"B5_{f}{'' if s == 83 else s}_{o}_s{k}"] = {"option": o, "foot": f, "spacing": s, "seed": k, "top": value(o, f, s, k)}
    return P


def test_effects_recover_additive_effects_and_weight_cells_equally():
    """요인끼리 더해지는 값이면 수준 사이의 차가 그대로 나온다. 씨앗 수가 다른 칸이 있어도 조합은 같은 무게다(씨앗 5개짜리 칸이 평균을 끌지 않는다)."""
    opt, foot, sp = {"R3": 0.0, "W1": 0.02, "W2": 0.01}, {"flat": 0.0, "rocker": 0.07, "toe": 0.04}, {83: 0.0, 66: -0.01}
    P = _policies(lambda o, f, s, k: 0.35 + opt[o] + foot[f] + sp[s], seeds={("R3", "flat", 83): 5, ("R3", "rocker", 83): 5})
    E = W.effects(P, "top")
    assert E["n"] == 42 and E["cells"] == 18 and E["df"] == 24
    d = {c["label"]: c for c in E["contrasts"]}
    assert d["서보 W1 − R3"]["diff"] == pytest.approx(0.02) and d["서보 W2 − R3"]["diff"] == pytest.approx(0.01)
    assert d["굴림 발 − 평발"]["diff"] == pytest.approx(0.07) and d["앞꿈치 굴림 − 평발"]["diff"] == pytest.approx(0.04)
    assert d["발 간격 66 − 83 mm"]["diff"] == pytest.approx(-0.01)
    assert E["seed_sd"] == pytest.approx(0.0, abs=1e-9) and all(c["beyond_seed"] for c in E["contrasts"])       # 씨앗 차이가 0이면 어떤 차도 그보다 크다
    sh = E["share"]
    assert sh["option"] + sh["foot"] + sh["spacing"] == pytest.approx(1.0) and sh["rest"] == pytest.approx(0.0, abs=1e-9) and sh["foot"] > sh["option"] > sh["spacing"]
    assert E["levels"]["foot"]["rocker"]["mean"] - E["levels"]["foot"]["flat"]["mean"] == pytest.approx(0.07)


def test_effects_interval_comes_from_within_cell_seed_variance():
    """95% 반폭 = t(자유도) × √(s² × (Σ 1/n ÷ m² 두 쪽 합)). 씨앗이 ±e로 갈리면 s² = 2e²(칸마다 씨앗 2개)이고, 차가 반폭보다 작으면 '씨앗 차이 안'이다."""
    e = 0.02
    P = _policies(lambda o, f, s, k: 0.40 + (0.005 if o == "W1" else 0.0) + (0.08 if f == "rocker" else 0.0) + (e if k == 1 else -e))
    E = W.effects(P, "top")
    assert E["df"] == 18 and E["seed_sd"] == pytest.approx(math.sqrt(2) * e)
    from scipy import stats
    t = stats.t.ppf(0.975, 18)
    d = {c["label"]: c for c in E["contrasts"]}
    half_opt = t * math.sqrt(2 * e * e * 2 * (6 * 0.5 / 36))               # 수준마다 조합 6개 × 씨앗 2개
    assert d["서보 W1 − R3"]["half"] == pytest.approx(half_opt) and not d["서보 W1 − R3"]["beyond_seed"]
    assert d["굴림 발 − 평발"]["beyond_seed"] and d["굴림 발 − 평발"]["half"] == pytest.approx(half_opt)
    half_sp = t * math.sqrt(2 * e * e * 2 * (9 * 0.5 / 81))                # 발 간격은 수준마다 조합 9개
    assert d["발 간격 66 − 83 mm"]["half"] == pytest.approx(half_sp)
    w = dict((lv, (dd, hh)) for lv, dd, hh in W.within(P, "top", "option", "W1", "R3", "foot"))
    assert set(w) == set(W.FEET) and w["rocker"][0] == pytest.approx(0.005) and w["rocker"][1] > half_opt   # 발 하나 안에서는 조합이 둘뿐이라 구간이 넓다


def test_at_speed_reads_between_neighbouring_commands():
    """실제 속도가 0.30 m/s가 되는 자리의 값: 이웃한 두 명령 사이를 곧게 잇는다. 넘어진 명령은 빼고, 0.30에 못 미치면 None."""
    d = {0.25: {"speed": 0.24, "cot": 4.0, "fell": False}, 0.30: {"speed": 0.28, "cot": 3.6, "fell": False}, 0.35: {"speed": 0.32, "cot": 3.2, "fell": False},
         0.40: {"speed": 0.36, "cot": 3.0, "fell": True}}
    assert W._at_speed(d, "cot") == pytest.approx(3.4) and W._at_speed(d, None) == pytest.approx(0.325)
    assert W._at_speed({0.30: {"speed": 0.25, "cot": 3.0, "fell": False}, 0.35: {"speed": 0.29, "cot": 2.9, "fell": False}}, "cot") is None
    slow = dict(d)
    slow[0.35] = {"speed": 0.32, "cot": 3.2, "fell": True}
    assert W._at_speed(slow, "cot") is None                                 # 0.30을 넘는 명령이 넘어진 것뿐이면 읽을 자리가 없다


def test_policies_collect_sweep_random_push_and_turn_rows():
    """평가가 남긴 줄에서 정책마다의 값: 가장 빠른 속도(넘어진 명령 빼고), 무작위 넘어짐 %, 정지턱에 닿은 실행 %, 폰 하중의 99% 자리, 밀림 회복 최소, 180° 도는 시간."""
    run = "B5_rocker66_W1_s2"
    row = lambda v, sp, fell=False: {"run": run, "vx": v, "model": "judge", "fell": fell, "speed": sp, "cot": 3.0, "power_w": 20.0, "midstance_knee_deg": 2.0, "sway": 0.003,
                                     "face_w_rms_dps": 20.0, "face_a_rms": 2.5, "face_a_max": 9.0, "phone_avg_n": 1.5, "sat_ratio_max": 0.3, "self_contact_ratio": 0.0}
    sweep = [row(0.30, 0.28), row(0.35, 0.33), row(0.45, 0.50, fell=True), {"run": "B4_rocker_R3_s1", "vx": 0.30, "model": "judge", "fell": False, "speed": 0.3}]
    rb = [{"run": run, "fell": k == 0, "rand": {"gear_model": k % 2 == 0}, "stops": {"l_knee:lo": {"nm": 1.0}} if k in (1, 3) else ({"r_ankle_pitch:lo": {"nm": 1.0}} if k == 5 else {}),
           "phone_avg_n": 1.0 + 0.1 * k} for k in range(10)]
    push = {run: {"front": {"min": 1.5}, "back": {"min": 0.7}, "left": {"min": 1.0}, "right": {"min": 0.9}}}
    turn = [{"run": run, "vx": 0.15, "wz": 1.2, "fell": False, "t_180": 3.4}, {"run": run, "vx": 0.0, "wz": 1.2, "fell": False, "t_180": 4.4}]
    P = W.policies(sweep, rb, push, {run: {"front": {"min": 1.2}, "back": {"min": 1.1}}}, turn)
    assert set(P) == {run}
    p = P[run]
    assert (p["option"], p["foot"], p["spacing"], p["seed"]) == ("W1", "rocker", 66, 2)
    assert p["top"] == pytest.approx(0.33) and p["sweep_fell"] == 1 and p["cot"] == pytest.approx(3.0) and p["sway"] == pytest.approx(3.0)
    assert p["fell_pct"] == pytest.approx(10.0) and p["robust_n_gear"] == 5 and p["robust_fell_gear"] == 1
    assert p["stop_knee_pct"] == pytest.approx(100 * 2 / 9) and p["stop_any_pct"] == pytest.approx(100 * 3 / 9)
    assert 1.0 < p["phone_p99"] <= 1.9                                      # 기어 모형이 없고 넘어지지 않은 실행(1, 3, 5, 7, 9)의 값에서
    assert p["push_min"] == pytest.approx(0.7) and p["push_side"] == pytest.approx(0.95) and p["stand_min"] == pytest.approx(1.1) and p["t180"] == pytest.approx(3.4)


def test_add_joints_reads_values_at_the_goal_speed_and_keeps_out_of_range_commands_as_reference():
    """덧붙임(sim.walk.w3_joints)의 줄을 정책 값에 더한다: 관절 값은 학습 범위 안 명령 사이에서 실제 0.30 m/s가 되는 자리, 가장 빠른 속도는 범위 밖 명령까지, 넘어진 명령은 따로 적는다."""
    run = "B5_toe_W1_s1"
    P = {run: {"option": "W1", "foot": "toe", "spacing": 83, "seed": 1}}
    j = lambda rms, clip: {"hip_pitch": {"rms_ratio": rms, "clip": clip}, "knee": {"rms_ratio": 1.0, "clip": 0.0}, "ankle_pitch": {"rms_ratio": 2.0, "clip": 0.1}, "hip_roll": {"rms_ratio": 0.5, "clip": 0.0}}
    rows = [{"run": run, "vx": 0.25, "fell": False, "speed": 0.26, "joints": j(1.0, 0.10)}, {"run": run, "vx": 0.30, "fell": False, "speed": 0.31, "joints": j(1.5, 0.20)},
            {"run": run, "vx": 0.45, "fell": False, "speed": 0.44, "joints": j(2.0, 0.40)}, {"run": run, "vx": 0.55, "fell": False, "speed": 0.50, "joints": j(9.0, 0.90)},
            {"run": run, "vx": 0.60, "fell": True}, {"run": "B5_flat_R3_s9", "vx": 0.30, "fell": False, "speed": 0.30, "joints": j(1.0, 0.0)}]
    W.add_joints(P, rows)
    p = P[run]
    assert set(P) == {run}                                                  # 평가에 없는 정책의 줄은 버린다
    assert p["rms_hip_pitch"] == pytest.approx(1.4) and p["sat_hip_pitch"] == pytest.approx(18.0)      # 실제 0.26과 0.31 m/s 사이의 0.30 자리(명령 0.55의 값 9.0은 섞이지 않는다)
    assert p["rms_ankle_pitch"] == pytest.approx(2.0) and p["sat045_hip_pitch"] == pytest.approx(40.0)
    assert p["top_ext"] == pytest.approx(0.50) and p["v060"] is None and p["ext_fell"] == [0.6]


def test_effect_tables_are_valid_markdown():
    P = _policies(lambda o, f, s, k: 0.35 + (0.07 if f == "rocker" else 0.0) + 0.01 * k)
    md = W.build(P)
    assert "### 요인의 효과 — 씨앗 차이와 견줌" in md and "### 씨앗마다의 값" in md and "**+0.070 ± " in md
    for block in re.split(r"\n\n+", md):
        rows = [ln for ln in block.split("\n") if ln.startswith("|")]
        if rows:
            assert len({ln.count("|") for ln in rows}) == 1, rows[0][:60]


def test_w3_summary_files_agree_with_each_other():
    """커밋한 W3 요약(조합 표·G1)과 효과 파일(정책마다의 값)이 같은 평가에서 나온 것인가: 조합 18개, 씨앗 수, 가장 빠른 속도가 서로 맞는다."""
    from cad import ROOT
    s, e = ROOT / "docs" / "reports" / "walk_w3" / "summary.json", ROOT / "docs" / "reports" / "walk_w3" / "effects.json"
    if not (s.exists() and e.exists()):
        pytest.skip("W3 요약이 아직 없다")
    S, E = json.loads(s.read_text(encoding="utf-8")), json.loads(e.read_text(encoding="utf-8"))
    P = E["policies"]
    assert len(S["combos"]) == 18 and len(S["g1"]["combos"]) == 18 and len(P) == 42
    for g, r in S["combos"].items():
        ps = [p for n, p in P.items() if n.startswith(g + "_s")]
        assert len(ps) == r["seeds"], g
    top = E["effects"]["top"]
    assert top["cells"] == 18 and top["df"] == 24 and len(top["contrasts"]) == 5
    assert all(p.get("rms_hip_pitch") is not None and p.get("top_ext") is not None for p in P.values())      # 관절 값이 모든 정책에 있다(w3_joints를 w3_report보다 먼저 돌렸다)


def test_stage4_criteria_of_the_final_policy():
    """4단계 보행(가상)의 완료 기준(관문 G1 기준 + 사용자 결정: 0.8 N·s 아래로 밀린 실행의 넘어짐 0 · 180° 전환 4초)과 마지막 정책의 대조 —
    docs/reports/walk_final/criteria.json(python -m sim.walk.w3 stage4 --summary <평가 요약>)이 params의 기준 값으로 만든 것이고 모두 통과다."""
    C = walk.cfg()["targets"]
    R = json.loads((w3.ROOT / "docs" / "reports" / "walk_final" / "criteria.json").read_text(encoding="utf-8"))
    assert (C["robust_push_max_ns"], C["turn_180_s_max"]) == (0.8, 4.0)                  # 사용자 결정 2026-11-20 · 2026-11-17
    assert R["targets"]["robust_push_max_ns"] == C["robust_push_max_ns"] and R["targets"]["turn_180_s_max"] == C["turn_180_s_max"]
    assert R["targets"]["speed"] == C["speed"] and R["targets"]["knee_deg_max"] == C["midstance_knee_deg_max"]
    assert [r["key"] for r in R["rows"]] == ["speed", "knee", "sway", "sweep", "robust", "turn"]
    assert R["pass"] and all(r["ok"] for r in R["rows"]) and R["seeds"] == 3
    rb = next(r for r in R["rows"] if r["key"] == "robust")
    assert rb["value"] == 0 and rb["n"] + R["above"][1] == 1000


def test_stage4_criteria_reads_the_push_bins():
    """밀기 세기 구간에서 기준 아래·위를 가른다. 구간이 기준에 걸치면 멈춘다."""
    bs = {"0.35": {"speed": [0.32, 0.0], "midstance_knee_deg": [2.0, 0.0], "sway": [0.004, 0.0], "fell": 0, "n": 3}}
    S = {"groups": {"X": {"runs": ["a"], "by_speed": bs}}, "turn": {"X@0.15@1.2": {"t_180": 3.9}},
         "robust": {"X": {"n": 10, "fell_by_push_ns": {"0.0~0.4": [0, 4], "0.4~0.8": [1, 3], "0.8~1.0": [2, 3]}}}}
    R = w3.stage4(S)
    rb = next(r for r in R["rows"] if r["key"] == "robust")
    assert (rb["value"], rb["n"], rb["ok"]) == (1, 7, False) and R["above"] == [2, 3] and not R["pass"]
    S["robust"]["X"]["fell_by_push_ns"] = {"0.0~0.5": [0, 5], "0.5~1.0": [0, 5]}
    with pytest.raises(AssertionError):
        w3.stage4(S)


def test_result_page_w3_values_come_from_the_committed_files():
    """결과 보고서 페이지의 W3 숫자(정책·조합 수, 요인 평균과 차)는 커밋한 W3 요약·효과 파일에서 오고, 원본에 W3 단계와 관문 G1 절이 있다."""
    from cad import ROOT
    e = ROOT / "docs" / "reports" / "walk_w3" / "effects.json"
    if not e.exists():
        pytest.skip("W3 요약이 아직 없다")
    from sim.walk import result_page as RP
    E = json.loads(e.read_text(encoding="utf-8"))
    D, V = {}, {}
    RP.collect_w3(D, V)
    top = E["effects"]["top"]
    c = {x["label"]: x for x in top["contrasts"]}
    assert V["w3.n_policies"] == "42" and V["w3.n_combos"] == "18" and V["w3.n_new"] == "32"
    assert V["w3.top.rocker"] == f'{top["levels"]["foot"]["rocker"]["mean"]:.3f}'
    assert float(V["w3.top.d.rocker"].replace("−", "-")) == pytest.approx(c["굴림 발 − 평발"]["diff"], abs=5e-4)
    assert len(D["w3"]["combos"]) == 18 and sum(len(x["seeds"]) for x in D["w3"]["combos"]) == 42
    page = (ROOT / "software" / "web" / "walk_result" / "index.html").read_text(encoding="utf-8")
    assert 'id="step-w3"' in page and 'id="g1"' in page and "⟪" not in page
