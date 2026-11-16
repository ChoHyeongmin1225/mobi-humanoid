"""W2 보고서 표: 요약(docs/reports/walk_w2/summary.json) → out/reports/walk_w2_tables.md.

    python -m sim.walk.w2_report [--summary 경로] [--out 경로]

보고서(docs/reports/walk_w2.md)에 넣는 숫자 표를 요약에서 만든다 — 숫자를 손으로 옮겨 치지 않는다. 표마다 함수 하나이고 md 글을 돌려준다.
값은 씨앗 평균 ± 씨앗 표준편차(씨앗이 하나면 평균만), 넘어진 씨앗이 있으면 '넘어짐 k/n'을 같이 적는다.
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

from cad import ROOT
from sim.walk.report_page import _group_label

SUMMARY = ROOT / "docs" / "reports" / "walk_w2" / "summary.json"
OUT = ROOT / "out" / "reports" / "walk_w2_tables.md"
ORDER = {"B0": 0, "B1": 1, "B2": 2, "B3": 3, "B4": 4, "B5": 5}
MAIN = r"B[1-5]_(flat|rocker)_R3(@real)?"          # 본 묶음(변형 꼬리 없음)
VAR = r"(B3_flat_R3|B4_rocker_R3|B5_rocker_R3)(_\w+)?"   # 변형을 건 세 바탕 묶음과 그 변형들(h5x06·h5x08·h3p1·h3m1·facew1·armc)
DIRS = (("front", "앞으로"), ("back", "뒤로"), ("left", "왼쪽으로"), ("right", "오른쪽으로"))   # 미는 방향(sim.walk.push DIRS: front = 로봇이 앞으로 밀린다)
GLANCE = (("speed", "실제 속도 (m/s)", 1.0, 2), ("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, 1), ("swing_knee_peak_deg", "휘두르는 무릎 (°)", 1.0, 0),
          ("heel_strike_ratio", "뒤꿈치 먼저 (%)", 100.0, 0), ("toe_off_ratio", "앞꿈치 나중 (%)", 100.0, 0), ("step_length_L", "걸음 길이 ÷ L", 1.0, 2),
          ("step_time", "걸음 시간 (s)", 1.0, 2), ("fall_ratio", "낙하 비율", 1.0, 2), ("cot", "이동 비용", 1.0, 1), ("face_w_rms_dps", "얼굴 각속도 (°/s)", 1.0, 0),
          ("sway", "옆 흔들림 (mm)", 1000.0, 1), ("self_contact_ratio", "다리끼리 닿음 (%)", 100.0, 1))
BY_SPEED = (("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, 1), ("swing_knee_peak_deg", "휘두르는 무릎 꼭대기 (°)", 1.0, 0), ("speed", "실제 속도 (m/s)", 1.0, 3),
            ("heel_strike_ratio", "뒤꿈치 먼저 닿은 걸음 (%)", 100.0, 0), ("cot", "이동 비용 (전기 에너지 ÷ m·g·거리)", 1.0, 2),
            ("face_w_rms_dps", "얼굴(폰) 각속도 RMS (°/s)", 1.0, 1))


def load(path=None) -> dict:
    return json.loads(Path(path or SUMMARY).read_text(encoding="utf-8"))


def groups(S: dict, pattern: str = MAIN) -> list:
    """묶음 이름을 조건 → 발 → 이름 순으로. pattern에 온전히 맞는 것만."""
    gs = [g for g in S["groups"] if re.fullmatch(pattern, g)]
    return sorted(gs, key=lambda g: (ORDER.get(S["groups"][g]["cond"], 9), S["groups"][g]["foot"], g))


def cell(a: dict | None, key: str, scale: float = 1.0, digits: int = 2, sd: bool = True) -> str:
    """요약의 한 칸([평균, 표준편차])을 글로. 값이 없으면 '–', 넘어진 씨앗이 있으면 뒤에 적는다."""
    if not a:
        return "–"
    fell = f" (넘어짐 {a['fell']}/{a['n']})" if a.get("fell") else ""
    if key not in a:
        return f"넘어짐 {a['fell']}/{a['n']}" if a.get("fell") else "–"
    m, s = a[key]
    txt = f"{m * scale:.{digits}f}"
    if sd and a.get("n_ok", 1) > 1:
        txt += f" ± {s * scale:.{digits}f}"
    return txt + fell


def md_table(head: list, rows: list) -> str:
    assert all("|" not in str(c) for r in rows for c in r), "표 칸에 | 를 쓰지 않는다"
    out = ["| " + " | ".join(head) + " |", "| " + " | ".join("---" for _ in head) + " |"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def glance(S: dict, v: str = "0.20", pattern: str = MAIN, b0_v: str = "0.10") -> str:
    """조건 × 발 한눈에: 명령 v에서의 지표 + 가장 빠른 걸음(넘어지지 않고 낸 가장 빠른 실제 속도 / 명령의 90% 넘게 따라간 가장 큰 명령).
    B0(지금 걸음)은 v에서 못 걸으니 b0_v에서."""
    head = ["조건", "명령 (m/s)", "넘어지지 않고 낸 가장 빠른 속도 (m/s)", "명령의 90%를 따라간 가장 큰 명령 (m/s)"] + [n for _k, n, _s, _d in GLANCE]
    rows = []
    for g in [x for x in sorted(S["groups"]) if x.startswith("B0_")] + groups(S, pattern):
        e = S["groups"][g]
        vv = b0_v if e["cond"] == "B0" else v
        a = e["by_speed"].get(vv)
        top = "–" if e.get("top_speed") is None else f"{e['top_speed']:.2f}"
        act = "–" if e.get("top_actual") is None else f"{e['top_actual']:.2f}"
        rows.append([_group_label(g, e), vv, act, top] + [cell(a, k, sc, dg, sd=False) if a and k in a else ("넘어짐" if a and a.get("fell") == a.get("n") else "–")
                                                    for k, _n, sc, dg in GLANCE])
    return md_table(head, rows)


def by_speed(S: dict, key: str, scale: float = 1.0, digits: int = 1, pattern: str = MAIN, speeds=None) -> str:
    """지표 하나를 묶음(행) × 명령 속도(열)로."""
    speeds = speeds or [f"{v:.2f}" for v in S["speeds"]]
    rows = [[_group_label(g, S["groups"][g])] + [cell(S["groups"][g]["by_speed"].get(v), key, scale, digits) for v in speeds] for g in groups(S, pattern)]
    return md_table(["조건 ＼ 명령 (m/s)"] + speeds, rows) if rows else "(결과 없음)"


def robust(S: dict, pattern: str = MAIN) -> str:
    """무작위 1,000회: 넘어진 비율(전체, 밀기 세기별), 밀기 뒤 2초 안에 넘어진 수(나머지는 밀기와 상관없이 넘어진 것)."""
    R = S.get("robust") or {}
    gs = [g for g in groups(S, pattern) if g in R]
    if not gs:
        return "(무작위 평가 결과 없음)"
    bins = [b for b in R[gs[0]]["fell_by_push_ns"] if any(R[g]["fell_by_push_ns"].get(b, [0, 0])[1] for g in gs)]      # 들어간 실행이 없는 구간(1.0 N·s 위)은 뺀다
    head = ["조건", "횟수", "넘어짐 (%)", "그중 밀기 뒤 2초 안", "기어 백래시를 넣은 실행의 넘어짐"] + [f"밀기 {b} N·s" for b in bins]
    rows = []
    for g in gs:
        e = R[g]
        rows.append([_group_label(g, S["groups"][g]), e["n"], f"{100 * e['fell_ratio']:.1f}", f"{e.get('fell_within_2s_of_push', '–')}/{e['fell']}",
                     f"{e['fell_backlash']}/{e['n_backlash']}" if "n_backlash" in e else "–"]
                    + [f"{100 * a / b:.0f}% ({a}/{b})" if b else "–" for a, b in (e["fell_by_push_ns"][k] for k in bins)])
    return md_table(head, rows)


def robust_speed(S: dict, pattern: str = MAIN) -> str:
    """무작위 평가에서 명령 속도 구간마다 넘어진 수 / 그 구간에 들어간 수."""
    R = S.get("robust") or {}
    gs = [g for g in groups(S, pattern) if g in R and R[g].get("fell_by_speed")]
    if not gs:
        return "(무작위 평가 결과 없음)"
    speeds = sorted({v for g in gs for v in R[g]["fell_by_speed"]})
    rows = [[_group_label(g, S["groups"][g])] + [(lambda c: f"{c[0]}/{c[1]}" if c else "–")(R[g]["fell_by_speed"].get(v)) for v in speeds] for g in gs]
    return md_table(["조건 ＼ 명령 (m/s)"] + speeds, rows)


def robust_loads(S: dict, pattern: str = MAIN) -> str:
    """무작위 평가에서 넘어지지 않은 실행의 폰 하중(순간 최대·5 ms 평균 최대)과 정지턱에 걸린 가장 큰 토크."""
    R = S.get("robust") or {}
    gs = [g for g in groups(S, pattern) if g in R]
    if not gs:
        return "(무작위 평가 결과 없음)"
    f = lambda e, k: "–" if e.get(k) is None else f"{e[k]:.2f}"
    rows = []
    for g in gs:
        e = R[g]
        rows.append([_group_label(g, S["groups"][g]), f(e, "phone_n_p50"), f(e, "phone_n_p99"), f(e, "phone_n_max"), f(e, "phone_avg_n_p99"), f(e, "phone_avg_n_max"),
                     f(e, "bl_phone_n_p50"), f(e, "bl_phone_n_p99"), f(e, "bl_phone_avg_n_p99")])
    return md_table(["조건", "폰 순간 최대 — 중앙 (N, 백래시 없는 실행)", "99% (N)", "최대 (N)", "5 ms 평균 99% (N)", "5 ms 평균 최대 (N)", "기어 모형을 넣은 실행 — 순간 중앙 (N)",
                     "순간 99% (N)", "5 ms 평균 99% (N)"], rows)


def _stop_cells(S: dict, key: str, z: dict) -> list:
    """정지턱 한 줄의 하중 칸: 10 ms 평균 최대(사양서 잣대), 응력 비(= 10 ms 평균 × 서보 토크에서의 비 ÷ 서보 토크), 3.7 넘어짐 최대, 1 ms 꼭대기."""
    from sim.walk.w2 import stop_ratio
    D = S.get("stop_design") or {}
    a10 = z.get("avg10_nm_max")
    ratio = None if a10 is None else stop_ratio(D, key, a10)
    d = D.get(key) or {}
    return ["–" if a10 is None else f"{a10:.2f}", "–" if ratio is None else f"{ratio:.2f}", "–" if d.get("servo_nm") is None else f"{d['servo_nm']:.2f}",
            "–" if d.get("falls_max_nm") is None else f"{d['falls_max_nm']:.2f}", f"{z['nm_max']:.1f}"]


STOP_NOTE = ("정지턱 하중은 사양서 8장의 잣대(10 ms 평균)로 본다. 응력 비 = 10 ms 평균 × (서보 토크에서의 응력 비) ÷ 서보 토크 — 단계 3.7 판정 표의 값(하중에 비례). "
             "사양서의 허용은 무너짐·흔한 넘어짐 1.0, 가장 나쁜 넘어짐 1.5이고 걷는 중에 닿는 경우의 기준은 없다 — 되풀이되는 하중이라 1.0을 넘으면 문제로 본다.")
STOP_HEAD = ["10 ms 평균 최대 (N·m)", "응력 비(허용 1.0)", "서보 토크 (N·m)", "3.7 넘어짐에서 받은 10 ms 평균 최대 (N·m)", "1 ms 꼭대기 (N·m, 참고)"]


STOP_KO = {("hip_pitch", "lo"): "고관절 피치 · 다리를 앞으로 드는 쪽", ("hip_pitch", "hi"): "고관절 피치 · 다리를 뒤로 뻗는 쪽", ("knee", "lo"): "무릎 · 펴는 쪽", ("knee", "hi"): "무릎 · 굽히는 쪽",
           ("ankle_pitch", "lo"): "발목 피치 · 발끝을 올리는 쪽", ("ankle_pitch", "hi"): "발목 피치 · 발끝을 내리는 쪽",
           ("shoulder_pitch", "lo"): "어깨 피치 · 팔을 앞으로 드는 쪽", ("shoulder_pitch", "hi"): "어깨 피치 · 팔을 뒤로 젖히는 쪽"}


JOINT_KO = {"ankle_roll": "발목 롤", "hip_yaw": "고관절 요", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치", "neck_pan": "목 팬", "neck_tilt": "목 틸트"}      # 방향 이름이 없는 관절(범위 끝으로만 적는다)


def stop_label(key: str) -> str:
    """정지턱 이름을 쉬운 말로: 'l_knee:lo' → '왼 무릎 · 펴는 쪽'. 방향은 params/robot.yaml joint_ranges의 주석 그대로다
    (고관절 피치 = 앞으로 −90·뒤로 +25, 무릎 0~103, 발목 피치 = 발끝 올림 −43·내림 +40, 고관절 롤 = 오른쪽은 바깥 −45·안 +20이고 왼쪽은 부호가 반대)."""
    joint, end = key.split(":")
    side = {"l_": "왼", "r_": "오른"}.get(joint[:2], "")
    name = joint[2:] if side else joint
    if name == "hip_roll":
        txt = "고관절 롤 · " + ("바깥으로 벌리는 쪽" if (end == "lo") == (side == "오른") else "안으로 모으는 쪽")
    else:
        txt = STOP_KO.get((name, end)) or f"{JOINT_KO.get(name, name)} · 범위 {'아래' if end == 'lo' else '위'} 끝"
    return f"{side} {txt}".strip()


def robust_stops(S: dict, pattern: str = MAIN) -> str:
    """무작위 평가에서 넘어지지 않은 실행이 정지턱에 닿은 것: 정지턱마다 닿은 실행 수와 하중(10 ms 평균 — 사양서 8장의 정지턱 설계 하중 잣대)."""
    R = S.get("robust") or {}
    rows = []
    for g in [x for x in groups(S, pattern) if x in R]:
        for k, z in sorted((R[g].get("stops_walking") or {}).items(), key=lambda kv: -kv[1].get("avg10_nm_max", kv[1]["nm_max"])):
            rows.append([_group_label(g, S["groups"][g]), stop_label(k), f"{z['runs']}/{R[g]['n'] - R[g]['fell']}"] + _stop_cells(S, k, z))
    return md_table(["조건", "정지턱", "닿은 실행 / 넘어지지 않은 실행"] + STOP_HEAD, rows) if rows else "넘어지지 않은 실행에서 정지턱에 닿은 조건이 없다."


def phone(S: dict, pattern: str = MAIN, limit: float | None = None, b0: bool = False) -> str:
    """폰 앞 방향 하중을 속도마다: 순간 최대 / 5 ms 평균 최대, 백래시 없음과 이름값 백래시. 한도 = 자석 최소 떼는 힘 ÷ 3(SPEC 5장).
    b0=True면 지금 걸음(B0) 묶음만 — 속도 눈금이 달라 표를 따로 낸다."""
    gs = [x for x in sorted(S["groups"]) if x.startswith("B0_")] if b0 else groups(S, pattern)
    speeds = sorted({v for g in gs for v in S["groups"][g]["by_speed"]}) if b0 else [f"{v:.2f}" for v in S["speeds"]]
    rows = []
    for g in gs:
        e = S["groups"][g]
        for name, k1, k2 in (("백래시 없음", "phone_n", "phone_avg_n"), ("백래시 0.25°(기어 모형)", "bl_phone_n", "bl_phone_avg_n")):
            cells = []
            for v in speeds:
                a = e["by_speed"].get(v)
                if not a or k1 not in a:
                    cells.append("넘어짐" if a and (a.get("bl_fell") if k1.startswith("bl_") else a.get("fell")) else "–")
                    continue
                t = f"{a[k1][0]:.1f} / {a[k2][0]:.1f}" if k2 in a else f"{a[k1][0]:.1f}"
                if k1.startswith("bl_") and a.get("bl_fell"):
                    t += f" (넘어짐 {a['bl_fell']}/{a['bl_n']})"
                elif not k1.startswith("bl_") and a.get("fell"):
                    t += f" (넘어짐 {a['fell']}/{a['n']})"
                cells.append(t)
            if all(c in ("–", "") for c in cells):
                continue
            rows.append([_group_label(g, e), name] + cells)
    head = ["조건", "서보 기어", *speeds]
    note = "" if limit is None else (f"\n\n한도(자석 최소 떼는 힘 ÷ 3) = {limit:.2f} N. 칸 = 순간 최대 / 5 ms 평균 최대 (N), 씨앗 평균. "
                                     "백래시 판의 값은 기어 모형(감쇠가 거의 없는 스프링, 25 Hz로 울림)이 부풀린 것이라 판단에는 백래시 없는 판을 쓴다(95번).")
    return (md_table(head, rows) if rows else "(결과 없음)") + note


def robust_by_speed(S: dict, key: str = "midstance_knee_deg", scale: float = 1.0, digits: int = 1, pattern: str = MAIN) -> str:
    """무작위 평가의 구간 지표(넘어지지 않은 구간 평균)를 묶음 × 명령 속도로."""
    R = S.get("robust") or {}
    gs = [g for g in groups(S, pattern) if g in R]
    if not gs:
        return "(무작위 평가 결과 없음)"
    speeds = sorted({v for g in gs for v in R[g]["by_speed"]})
    rows = [[_group_label(g, S["groups"][g])] + [f"{R[g]['by_speed'][v][key] * scale:.{digits}f} ({R[g]['by_speed'][v]['n']})" if key in R[g]["by_speed"].get(v, {}) else "–"
                                                 for v in speeds] for g in gs]
    return md_table(["조건 ＼ 명령 (m/s)"] + speeds, rows)


def push(S: dict, key: str = "push", pattern: str = MAIN, b0: bool = True) -> str:
    """밀림 회복: 방향마다 버티는 가장 큰 충격량 — 가장 불리한 때(걸음 위상 가운데 최솟값)와 중앙값, 씨앗 평균."""
    P = S.get(key) or {}
    gs = ([g for g in sorted(P) if g.startswith("B0")] if b0 else []) + [g for g in groups(S, pattern) if g in P]
    if not gs:
        return "(밀림 결과 없음)"
    rows = []
    for g in gs:
        e = P[g]
        label = _group_label(g, S["groups"][g]) if g in S["groups"] else g
        rows.append([label, f"{e['vx']:.2f}", e["n"]] + [f"{e[d][0]:.2f} / {e[d][1]:.2f}" if d in e else "–" for d, _n in DIRS])
    return md_table(["조건", "걷는 속도 (m/s)", "씨앗"] + [f"{n} 밀림 (N·s, 최소 / 중앙)" for _d, n in DIRS], rows)


def stops(S: dict, pattern: str = MAIN) -> str:
    """속도 스윕(무작위화 없음)에서 걷는 동안 정지턱에 닿은 것: 어느 정지턱, 어느 속도에서, 몇 번, 한 번의 충격량과 최대 토크.
    구속 정지턱의 최대 토크는 부딪는 한 단계에 멈추는 값이라 크게 나온다 — 세기는 충격량(N·m·s)으로 본다."""
    rows = []
    for g in [x for x in sorted(S["groups"]) if x.startswith("B0_")] + groups(S, pattern):
        e = S["groups"][g]
        for k, z in sorted((e.get("stops") or {}).items()):
            rows.append([_group_label(g, e), stop_label(k), ", ".join(f"{v:.2f}" for v in z["speeds"]), z["runs"], z["events"], f"{1000 * z['impulse_nms_max']:.1f}"] + _stop_cells(S, k, z))
    return md_table(["조건", "정지턱", "닿은 명령 속도 (m/s)", "닿은 실행 수", "닿은 횟수", "한 번의 충격량 (mN·m·s, 가장 큰 것)"] + STOP_HEAD, rows) if rows else "걷는 동안 정지턱에 닿은 조건이 없다."


def turn(S: dict, pattern: str = MAIN) -> str:
    """방향 전환: 제자리·걸으면서, 돌기 명령마다 실제 돌기 속도·180° 도는 시간·두 다리가 닿은 시간 비율."""
    T = S.get("turn") or {}
    rows = []
    for g in groups(S, pattern):
        for k in sorted(x for x in T if x.split("@")[0] == g and (len(x.split("@")) == 3 or "@real" not in g)):
            e = T[k]
            _g, vx, wz = k.split("@")
            t180 = "–" if e["t_180"] is None else f"{e['t_180']:.1f}" + (f" ({e['n_180']}/{e['n']})" if e.get("n_180", e["n"]) < e["n"] else "")
            rows.append([_group_label(g, S["groups"][g]), "제자리" if float(vx) == 0 else f"{float(vx):.2f} m/s로 걸으며", wz, f"{e['fell']}/{e['n']}", f"{e['yaw_rate']:.2f}",
                         f"{100 * e['yaw_rate'] / float(wz):.0f}", t180, f"{100 * e.get('self_contact_ratio', 0.0):.0f}"])
    head = ["조건", "걷기", "돌기 명령 (rad/s)", "넘어짐", "실제 돌기 속도 (rad/s)", "명령의 몇 %", "180° 도는 시간 (s)", "두 다리 닿음 (%)"]
    return md_table(head, rows) if rows else "(방향 전환 결과 없음)"


def bumps(S: dict, pattern: str = MAIN) -> str:
    B = S.get("bumps") or {}
    gs = [g for g in groups(S, pattern) if g in B]
    if not gs:
        return "(요철 바닥 결과 없음)"
    speeds = sorted({v for g in gs for v in B[g]})
    def one(a):
        off = f" · 바닥 밖으로 {a['off_track']}" if a.get("off_track") else ""       # 평가가 잘못된 실행(넘어짐으로 세지 않는다)
        return f"{a['fell']}/{a['n']}" + (f" · {a['speed'][0]:.2f}" if "speed" in a else "") + off
    rows = [[_group_label(g, S["groups"][g])] + [one(B[g][v]) if v in B[g] else "–" for v in speeds] for g in gs]
    return md_table(["조건 ＼ 명령 (m/s) — 넘어짐/횟수 · 실제 속도"] + speeds, rows)


def h2(S: dict) -> str:
    """H2 판정 표: 조건 × 발마다 느린 걸음(0.10)과 빠른 걸음(0.30)의 무릎, 두 천장 사이(0.20~0.30)에서 무릎 10° 아래·뒤꿈치 먼저 80% 위인가."""
    from sim.walk.w2 import hypotheses
    H = hypotheses(S)["H2"]
    rows = []
    for g in groups(S, r"B[2-5]_(flat|rocker)_R3"):
        r = H.get(g)
        if not r:
            continue
        k = lambda v, key: "–" if v not in r or not r[v].get(key) else f"{r[v][key][0]:.1f}"
        hl = lambda v: "–" if v not in r or not r[v].get("heel") else f"{100 * r[v]['heel'][0]:.0f}"
        rows.append([_group_label(g, S["groups"][g]), k("0.10", "knee"), k("0.20", "knee"), k("0.30", "knee"), k("0.40", "knee"), k("0.10", "swing"), k("0.30", "swing"),
                     hl("0.20"), hl("0.30"), "예" if r["between"]["knee_le_10"] else "아니오", "예" if r["between"]["heel_ge_0.8"] else "아니오",
                     "–" if r.get("top_actual") is None else f"{r['top_actual']:.2f}", "–" if r.get("top_speed") is None else f"{r['top_speed']:.2f}"])
    head = ["조건", "무릎 0.10", "무릎 0.20", "무릎 0.30", "무릎 0.40", "휘두름 0.10", "휘두름 0.30", "뒤꿈치 0.20 (%)", "뒤꿈치 0.30 (%)", "0.20~0.30 무릎 ≤ 10°",
            "0.20~0.30 뒤꿈치 ≥ 80%", "가장 빠른 실제 속도", "90%를 따라간 가장 큰 명령"]
    return md_table(head, rows) if rows else "(본 묶음 결과 없음)"


def variants(S: dict, base: str, tags: dict, keys, speeds) -> str:
    """변형 견줌(H3·H5·얼굴): base 묶음과 꼬리표가 붙은 묶음들을 명령 속도마다. tags = {표시 이름: 꼬리표 또는 None(base)}."""
    rows = []
    for name, tag in tags.items():
        g = base if tag is None else f"{base}_{tag}"
        e = S["groups"].get(g)
        if not e:
            continue
        for v in speeds:
            a = e["by_speed"].get(v)
            rows.append([name, v, "–" if not a else f"{a['fell']}/{a['n']}"] + [cell(a, k, sc, dg) if a and k in a else "–" for k, _n, sc, dg in keys])
    return md_table(["변형", "명령 (m/s)", "넘어짐"] + [n for _k, n, _s, _d in keys], rows) if rows else "(변형 결과 없음)"


ARM_KEYS = (("arm_amp_deg", "팔 진폭 (°, 좌우 평균)", 1.0, 1), ("arm_amp_diff_deg", "좌우 진폭 차 (°)", 1.0, 1), ("arm_offset_deg", "가운데 자리 치우침 (°, 큰 쪽)", 1.0, 1),
            ("arm_lr_corr", "두 팔 상관 (−1 = 서로 반대)", 1.0, 2), ("arm_leg_corr", "같은 쪽 다리와 상관 (−1 = 반대로)", 1.0, 2), ("arm_lag_ratio", "팔이 다리보다 늦음 (활보의 %)", 100.0, 0))


def arms(S: dict, speeds=("0.10", "0.20", "0.30"), pattern: str = MAIN) -> str:
    """팔 흔들기: 조건 × 속도마다 진폭·좌우 차·치우침·상관(사용자 피드백 2026-11-15 '손이 어색하게 흔들린다'를 숫자로)."""
    rows = []
    for g in groups(S, pattern):
        e = S["groups"][g]
        for v in speeds:
            a = e["by_speed"].get(v)
            if a and "arm_amp_deg" in a:
                rows.append([_group_label(g, e), v] + [cell(a, k, sc, dg) if k in a else "–" for k, _n, sc, dg in ARM_KEYS])
    return md_table(["조건", "명령 (m/s)"] + [n for _k, n, _s, _d in ARM_KEYS], rows) if rows else "(결과 없음)"


SHAPE_KEYS = (("self_contact_ratio", "두 다리 닿음 (%)", 100.0, 1), ("toe_out_deg", "발끝 벌어짐 (°)", 1.0, 1), ("toe_out_diff_deg", "발끝 좌우 차 (°)", 1.0, 1),
              ("foot_tilt_deg", "디딘 발 옆 기울기 (°)", 1.0, 1), ("foot_flat_ratio", "발바닥이 평평한 시간 (%)", 100.0, 0), ("foot_pitch_ic_deg", "닿는 순간 발끝 든 각 (°)", 1.0, 0),
              ("foot_pitch_to_deg", "떠나는 순간 발 기울기 (°, − = 뒤꿈치 들림)", 1.0, 0), ("step_len_asym", "걸음 길이 좌우 차 (%)", 100.0, 0), ("trunk_roll_mean_deg", "몸통 옆으로 기운 각 (°)", 1.0, 1), ("trunk_pitch_mean_deg", "몸통 앞(+)뒤(−)로 기운 각 (°)", 1.0, 1),
              ("trunk_roll_amp_deg", "몸통 좌우 흔들림 폭 (±°)", 1.0, 1), ("face_w_roll_dps", "얼굴 각속도 롤 (°/s)", 1.0, 0), ("face_w_pitch_dps", "피치 (°/s)", 1.0, 0),
              ("face_w_yaw_dps", "요 (°/s)", 1.0, 0))


def shape(S: dict, speeds=("0.10", "0.20", "0.30"), pattern: str = MAIN) -> str:
    """걸음 모양 점검: 두 다리가 닿는가, 발끝을 벌리는가, 좌우가 같은가, 발이 평평한가, 몸통이 기울거나 뒤뚱거리는가, 얼굴 각속도의 축."""
    rows = []
    for g in groups(S, pattern):
        e = S["groups"][g]
        for v in speeds:
            a = e["by_speed"].get(v)
            if a and "toe_out_deg" in a:
                rows.append([_group_label(g, e), v] + [cell(a, k, sc, dg, sd=False) if k in a else "–" for k, _n, sc, dg in SHAPE_KEYS])
    return md_table(["조건", "명령 (m/s)"] + [n for _k, n, _s, _d in SHAPE_KEYS], rows) if rows else "(결과 없음)"


H5_KEYS = (("trunk_roll_amp_deg", "몸통 좌우 기울기 진폭 (°)", 1.0, 2), ("sway", "옆 흔들림 (mm)", 1000.0, 1), ("step_width", "걸음 폭 (mm)", 1000.0, 0), ("speed", "실제 속도 (m/s)", 1.0, 3),
           ("cot", "이동 비용", 1.0, 2))
H3_KEYS = (("fall_ratio", "낙하 비율", 1.0, 3), ("cot", "이동 비용", 1.0, 2), ("cot_act", "이동 비용(서보 일만)", 1.0, 2), ("speed", "실제 속도 (m/s)", 1.0, 3),
           ("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, 1), ("capture_err_x", "포획 오차 앞뒤 (m)", 1.0, 3))
ARMC_KEYS = (("arm_amp_deg", "팔 진폭 (°, 한쪽)", 1.0, 1), ("arm_lag_ratio", "팔이 다리보다 늦음 (활보의 %)", 100.0, 0), ("arm_leg_corr", "같은 쪽 다리와 상관 (−1 = 반대로)", 1.0, 2),
             ("arm_lr_corr", "두 팔 상관", 1.0, 2), ("speed", "실제 속도 (m/s)", 1.0, 3), ("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, 1), ("cot", "이동 비용", 1.0, 2),
             ("face_w_rms_dps", "얼굴 각속도 RMS (°/s)", 1.0, 1), ("face_w_yaw_dps", "그 가운데 좌우로 도는 쪽 (°/s)", 1.0, 1))
FACE_KEYS = (("face_w_rms_dps", "얼굴 각속도 RMS (°/s)", 1.0, 1), ("trunk_roll_amp_deg", "몸통 좌우 흔들림 폭 (±°)", 1.0, 1), ("trunk_pitch_mean_deg", "몸통 앞(+)뒤(−) 기운 각 (°)", 1.0, 1),
             ("speed", "실제 속도 (m/s)", 1.0, 3), ("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, 1), ("swing_knee_peak_deg", "휘두르는 무릎 (°)", 1.0, 0),
             ("step_time", "걸음 시간 (s)", 1.0, 2), ("foot_tilt_deg", "디딘 발 옆 기울기 (°)", 1.0, 1), ("cot", "이동 비용", 1.0, 2))


def _phone_limit() -> float:
    from sim import walk
    return float(walk.robot_params().head.pull_off_min_n) / 3.0            # SPEC 5장: 자석 떼는 힘은 시뮬 최대의 3배 이상


def build(S: dict) -> str:
    sp = [f"{v:.2f}" for v in S["speeds"]]
    parts = ["# W2 표 (요약에서 만든 것 — 손으로 고치지 않는다)", "",
             "값 = 씨앗 평균 ± 씨앗 표준편차. 판정 모델, 무작위화 없음(무작위 표만 빼고).", "",
             "## 한눈에 — 명령 0.20 m/s (B0는 0.10)", "", glance(S, "0.20"), "",
             "## 한눈에 — 명령 0.30 m/s (B0는 0.10)", "", glance(S, "0.30"), ""]
    for k, n, sc, dg in BY_SPEED:
        parts += [f"## 속도마다 — {n}", "", by_speed(S, k, sc, dg), ""]
    parts += ["## 걸음 모양 점검", "", shape(S), "",
              "## 팔 흔들기", "", arms(S), "",
              "## H2 판정에 쓰는 숫자", "", h2(S), "",
              "## 폰 앞 방향 하중 — 속도마다", "", phone(S, limit=_phone_limit()), "",
              "### 지금 걸음(B0)", "", phone(S, b0=True), "",
              "## 무작위 1,000회", "", robust(S), "",
              "### 명령 속도 구간마다 넘어진 수 / 들어간 수", "", robust_speed(S), "",
              "### 넘어지지 않은 실행의 폰 하중", "", robust_loads(S), "",
              "한도 3.33 N은 사양서가 '걷기·고개 동작' 시뮬 최대에 두는 값이다(위 '폰 앞 방향 하중 — 속도마다' 표). 이 표는 밀기·무작위화를 넣은 실행이라 그 규칙의 대상은 아니고 여유를 보는 참고 값이다.", "",
              "### 넘어지지 않은 실행이 정지턱에 닿은 것", "", robust_stops(S), "",
              STOP_NOTE, "",
              "### 무작위 평가 구간의 지지 중간 무릎 (°, 괄호 = 구간 수)", "", robust_by_speed(S), "",
              "## 밀림 회복 — 걷는 중", "", push(S, "push"), "",
              "## 밀림 회복 — 서 있을 때", "", push(S, "stand"), "",
              "## 걷는 동안 정지턱에 닿은 것(속도 스윕)", "", stops(S), "",
              STOP_NOTE, "",
              "## 방향 전환", "", turn(S), "",
              "## 요철 바닥 ±3 mm", "", bumps(S), "",
              "## H5 — 고관절 롤 토크 한계(B3 평발)", "",
              variants(S, "B3_flat_R3", {"1.0배(지금)": None, "0.8배": "h5x08", "0.6배": "h5x06"}, H5_KEYS, [v for v in ("0.15", "0.25", "0.35") if v in sp]), "",
              "## H3 — 낙하 보상(B4 굴림 발)", "",
              variants(S, "B4_rocker_R3", {"−1": "h3m1", "0(기본)": None, "+1": "h3p1"}, H3_KEYS, [v for v in ("0.20", "0.30", "0.40") if v in sp]), "",
              "## 얼굴 각속도 벌점(B5 굴림 발)", "",
              variants(S, "B5_rocker_R3", {"기본(0.2)": None, "키움(1.0)": "facew1"}, FACE_KEYS, [v for v in ("0.10", "0.20", "0.30") if v in sp]), "",
              "## 얼굴 각속도 벌점(B3 평발)", "",
              variants(S, "B3_flat_R3", {"기본(0.2)": None, "키움(1.0)": "facew1"}, FACE_KEYS, [v for v in ("0.10", "0.20", "0.30") if v in sp]), "",
              "## 팔을 다리에 묶는 보상(B5 굴림 발)", "",
              variants(S, "B5_rocker_R3", {"기본(세로 각운동량 줄이기)": None, "팔을 같은 쪽 다리에 묶음": "armc"}, ARMC_KEYS, [v for v in ("0.10", "0.20", "0.30", "0.40") if v in sp]), "",
              "## B1 — ZMP 참조 따라 하기(평발)", "", by_speed(S, "speed", 1.0, 3, pattern=r"B1_flat_R3"), "",
              "## 변형 — 무작위 1,000회·밀림 회복·방향 전환(바탕 묶음과 나란히)", "",
              "바탕 묶음은 씨앗 5개, 변형은 씨앗 2~3개다. 무작위 평가는 묶음마다 1,000회(묶음이 달라도 같은 밀기·무작위화 순서)를 그 묶음의 씨앗들에 돌려 가며 건다.", "",
              "### 변형 — 무작위 1,000회", "", robust(S, VAR), "",
              "### 변형 — 넘어지지 않은 실행의 폰 하중", "", robust_loads(S, VAR), "",
              "### 변형 — 넘어지지 않은 실행이 정지턱에 닿은 것", "", robust_stops(S, VAR), "",
              "### 변형 — 밀림 회복(걷는 중)", "", push(S, "push", VAR, b0=False), "",
              "### 변형 — 밀림 회복(서 있을 때)", "", push(S, "stand", VAR, b0=False), "",
              "### 변형 — 방향 전환", "", turn(S, VAR), ""]
    return "\n".join(parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--summary", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    out = Path(a.out) if a.out else OUT
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(build(load(a.summary)), encoding="utf-8")
    print(f"[w2] 표 → {out}")


if __name__ == "__main__":
    main()
