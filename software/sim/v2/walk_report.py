"""v2 본 학습(단계 E) 보고서: out/v2/rl의 평가 결과 → docs/reports/v2_walk/summary.json → docs/reports/v2_walk.md.

    python -m sim.v2.walk_report            # 요약 파일을 쓰고(평가 결과를 모은다 — out/이 있어야 한다) 표를 찍는다
    python -m sim.v2.walk_report write      # 요약 파일만으로 보고서를 쓴다(out/ 없이도 된다)

보고서의 글은 `walk_report_text.md`(틀)에 있고 `@@이름@@` 자리에 표와 숫자를 끼운다 — 보고서 md는 손으로 고치지 않는다.
학습 결과(out/)는 저장소에 넣지 않는다 — 보고서에 쓴 숫자는 summary.json에 남긴다.
"""
from __future__ import annotations

import json
from pathlib import Path

from sim.v2 import compare

ROOT = Path(__file__).resolve().parents[3]
DOC = ROOT / "docs" / "reports" / "v2_walk"
RL = ROOT / "out" / "v2" / "rl"

# 묶음: 꼬리표 → (몸, 씨앗들, 이름)
SETS = {
    "box": ("D", (1, 2), "style3", "상자 모양으로 학습(예전, 1,303 g)"),
    "cad": ("D", (1, 2), "cad", "실제 모양 · 지금 발"),
    "f1": ("D", (1, 2), "f1", "실제 모양 · 네모 평발"),
    "r0": ("D", (1, 2), "r0", "실제 모양 · 굴림발"),
    "f2": ("D", (1, 2), "f2", "실제 모양 · 둥근 네모 평발"),
    "r2": ("D", (1, 2), "r2", "실제 모양 · 굴림발(밑창 덧대기)"),
    "e3": ("D", (1,), "e3", "본 학습 조건의 시험 · 지금 발"),
    "er0": ("D", (1,), "er0", "본 학습 조건의 시험 · 굴림발"),
    "ref_box": ("ref", (1, 2), "", "잣대(상자 모양, 예전)"),
    "ref": ("ref", (1, 2), "cad", "잣대(그쪽 충돌 모양)"),
    "e": ("D", (1, 2, 3), "e", "본 학습 조건"),
}
GAIT_COMMANDS = ["앞 0.3", "앞 0.2", "앞 0.1", "뒤 0.2", "옆 0.15", "돌기 0.8", "서기", "서기 + 몸짓", "앞 0.2 + 몸짓", "돌기 0.8 + 몸짓"]


def collect() -> dict:
    out = {}
    for key, (body, seeds, tag, label) in SETS.items():
        s = compare.summary(tag, body, seeds)
        if not s:
            continue
        out[key] = {"label": label, "body": body, "tag": tag, "eval": s, "gait": compare.gait(tag, body, seeds)}
    # 상자로 배운 정책을 실제 모양에서 다시 평가한 것(씨앗 1)
    p = RL / "D_s1_style3"
    if (p / "eval_cad.json").exists():
        a, b = json.loads((p / "eval.json").read_text(encoding="utf-8")), json.loads((p / "eval_cad.json").read_text(encoding="utf-8"))
        row = lambda e: {"push_walk": {str(r["v"]): r["fell"] for r in e["push_walk"]}, "push_stand": {str(r["v"]): r["fell"] for r in e["push_stand"]},
                         "speed": {str(r["cmd"]): r["speed"] for r in e["speeds"]}}
        out["mismatch"] = {"trained_and_run_on_boxes": row(a), "same_policy_on_real_shapes": row(b)}
    # 지금 발로 배운 정책(씨앗 1)을 다른 조건에서 돌린 것: 딱딱한 네모 발(eval_on_f1) · 본 학습의 서보 물리(eval_physics_e)
    p = RL / "D_s1_cad"
    cross = {}
    for name in ("eval", "eval_on_f1", "eval_physics_e"):
        if (p / f"{name}.json").exists():
            e = json.loads((p / f"{name}.json").read_text(encoding="utf-8"))
            cross[name] = {"speed": {str(r["cmd"]): r["speed"] for r in e["speeds"]}, "push_walk": {str(r["v"]): r["fell"] for r in e["push_walk"]},
                           "push_stand": {str(r["v"]): r["fell"] for r in e["push_stand"]}, "limit": e["servo_values"]["limit"],
                           "tau_p99": {j: v["tau_p99"] for j, v in e["servo_at_0.3"].items()}, "at_limit": max(v["at_limit"] for v in e["servo_at_0.3"].values())}
    if cross:
        out["cross"] = cross
    return out


def tables(S: dict) -> str:
    L = []

    def block(title: str, keys: list):
        have = [k for k in keys if k in S]
        if not have:
            return
        tags = [S[k]["tag"] for k in have]
        body = S[have[0]]["body"]
        if len({S[k]["body"] for k in have}) > 1:               # 몸이 섞이면 묶음마다 따로 뽑아 옆으로 잇는다
            cols = [compare.table([S[k]["tag"]], S[k]["body"], SETS[k][1], {S[k]["tag"]: S[k]["label"]}).splitlines() for k in have]
            merged = [cols[0][i] + "".join(" " + c[i].split("|", 2)[2].strip() for c in cols[1:]) for i in range(len(cols[0]))]
            L.extend([f"### {title}", "", *merged, ""])
            return
        L.extend([f"### {title}", "", compare.table(tags, body, SETS[have[0]][1], {S[k]["tag"]: S[k]["label"] for k in have}), ""])

    block("실제 모양 — 다시 학습", ["cad", "box", "ref", "ref_box"])
    block("발 모양", ["cad", "f2", "f1", "r0", "r2"])
    block("본 학습 조건의 시험(씨앗 1, 2,500번 · IMU 오차와 발 마찰 조건을 넣기 전)", ["e3", "er0"])
    block("본 학습", ["e"])
    for title, keys in (("걸음 — 발 모양", ["cad", "f2", "f1", "r0", "r2"]), ("걸음 — 본 학습 조건의 시험", ["e3", "er0"]), ("걸음 — 본 학습", ["e"])):
        have = [k for k in keys if k in S]
        if have:
            L.extend([f"### {title}", "", compare.gait_table([S[k]["tag"] for k in have], GAIT_COMMANDS, S[have[0]]["body"], SETS[have[0]][1], {S[k]["tag"]: S[k]["label"] for k in have}), ""])
    return "\n".join(L)


def criteria(run: str, ev: str = "eval", ga: str = "gait") -> dict:
    """통과 기준(스스로 정한 것 189의 (나)) — 실행 하나의 평가 · 걸음 결과로 ①~④를 본다. ⑤(CPU 물리)는 내보낸 뒤 `cpu_checks`.
    ev · ga: 결과 파일 이름(<run>/<ev>.json · <ga>.json) — 다른 모양에서 다시 잰 것(evaluate · gait의 --name)을 볼 때."""
    e = json.loads((RL / run / f"{ev}.json").read_text(encoding="utf-8"))
    g = json.loads((RL / run / f"{ga}.json").read_text(encoding="utf-8"))["commands"]
    sp = {r["cmd"]: r["speed"] for r in e["speeds"]}
    pw = {r["v"]: r["fell"] for r in e["push_walk"]}
    ps = {r["v"]: r["fell"] for r in e["push_stand"]}
    sv = e["servo_at_0.3"]
    tau, lim = max(v["tau_p99"] for v in sv.values()), max(v["at_limit"] for v in sv.values())
    ges = {k: v["fell"] for k, v in g.items() if "몸짓" in k}
    c = {"1 속도": sp[0.2] >= 0.16 and sp[0.3] >= 0.24 and sp[0.1] >= 0.05, "2 밀림 0.3": pw[0.3] < 0.02 and ps[0.3] < 0.02,
         "3 몸짓": bool(ges) and max(ges.values()) == 0.0, "4 서보": tau < 0.8 and lim < 0.005}
    return {"run": run, "pass": c, "all": all(c.values()), "speed": sp, "push_walk": pw, "push_stand": ps, "tau_p99": tau, "at_limit": lim, "gesture_fell": ges,
            "score": pw[0.4] + pw[0.5] + ps[0.4] + ps[0.5]}


def cpu_checks(folder) -> dict:
    """통과 기준 ⑤: 내보낸 정책을 CPU 물리에서 — 걷는지, 학습 범위의 나쁜 끝과 IMU 2° 오차에서 0.3 m/s 밀림에 얼마나 넘어지는지(조건마다 32번)."""
    import numpy as np

    from sim.v2.cpu_walk import walk
    out = {"walk": {}, "push": {}}
    for label, cmd in (("서기", (0.0, 0.0, 0.0)), ("앞 0.2", (0.2, 0.0, 0.0)), ("앞 0.3", (0.3, 0.0, 0.0)), ("뒤 0.2", (-0.2, 0.0, 0.0)), ("옆 0.15", (0.0, 0.15, 0.0)), ("돌기 0.8", (0.0, 0.0, 0.8))):
        r = walk(folder, cmd, seconds=10.0)
        out["walk"][label] = {k: r[k] for k in ("fell", "vx", "vy", "wz", "tilt_max_deg", "tau_p99")}
    hard = {"가운데 값": {}, "나쁜 끝(지연 35 ms · 마찰 1.2배 · 6.4 V)": {"lag": 7, "load": 1.2, "volts": 6.4}, "IMU 앞뒤 +2° · 좌우 +2°": {"imu_tilt_deg": (2.0, 2.0)},
            "IMU 앞뒤 −2° · 좌우 −2°": {"imu_tilt_deg": (-2.0, -2.0)}, "나쁜 끝 + IMU 2°": {"lag": 7, "load": 1.2, "volts": 6.4, "imu_tilt_deg": (2.0, 2.0)}}
    for label, kw in hard.items():
        fell = []
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            for ph in range(8):
                fell.append(walk(folder, (0.2, 0.0, 0.0), seconds=8.0, push=(0.3 * d[0], 0.3 * d[1]), push_t=4.0 + 0.09 * ph, seed=1 + ph, **kw)["fell"])
        out["push"][label] = float(np.mean(fell))
    out["pass"] = (not any(v["fell"] for v in out["walk"].values())) and max(out["push"].values()) < 0.05
    out["no_imu"] = {}                                          # IMU가 없는 것처럼(각속도 0 · 중력 방향 고정) — 서기와 걷기
    for label, cmd in (("서기", (0.0, 0.0, 0.0)), ("앞 0.2", (0.2, 0.0, 0.0)), ("돌기 0.8", (0.0, 0.0, 0.8))):
        r = walk(folder, cmd, seconds=10.0, imu=False)
        out["no_imu"][label] = {"fell": r["fell"], "seconds": r["seconds"], "tilt_max_deg": r["tilt_max_deg"]}
    return out


POLICY = ROOT / "software" / "sim" / "v2" / "policy"
TEXT = Path(__file__).with_name("walk_report_text.md")
PUSH = ("0.3", "0.4", "0.5", "0.6")
KO_JOINT = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤"}


def _pct(x) -> str:
    return "–" if x is None else f"{100 * x:.0f}%"


def _num(d: dict, k):
    """json에서 읽은 dict는 열쇠가 글자다(0.3 → "0.3")."""
    return d[str(k)] if str(k) in d else d[k]


FOOT_KO = {"cad": "지금 발", "f2": "둥근 네모 평발", "f1": "네모 평발", "r0": "굴림발(이상적인 모양)", "r2": "굴림발(밑창 덧대기)"}


def _set_table(S: dict, keys: list, labels: dict | None = None) -> str:
    """summary.json의 묶음들을 나란히 놓은 표(평가 결과) — 요약 파일만으로 만든다. labels = 열 이름을 바꿀 때."""
    have = [k for k in keys if k in S]
    labels = labels or {}
    line = lambda label, f: f"| {label} | " + " | ".join(f(S[k]["eval"]) for k in have) + " |"
    sp = lambda e, c: "–" if _num(e["speed"], c) is None else f"{_num(e['speed'], c):.2f}"
    out = ["| | " + " | ".join(labels.get(k, S[k]["label"]) for k in have) + " |", "| --- |" + " --- |" * len(have),
           line("학습 횟수", lambda e: str(e["n"])),
           line("0.2 · 0.3 · 0.4 m/s 명령의 속도", lambda e: " · ".join(sp(e, c) for c in (0.2, 0.3, 0.4))),
           line("0.1 m/s 명령의 속도", lambda e: sp(e, 0.1)),
           line("걷는 중 0.3 · 0.4 · 0.5 · 0.6 m/s로 밀었을 때 넘어진 비율", lambda e: " · ".join(_pct(_num(e["push_walk"], v)) for v in (0.3, 0.4, 0.5, 0.6))),
           line("서 있을 때 〃", lambda e: " · ".join(_pct(_num(e["push_stand"], v)) for v in (0.3, 0.4, 0.5, 0.6))),
           line("걸을 때 서보 토크(상한 대비, 가장 센 1% 순간)", lambda e: f"{_pct(e.get('tau_p99'))}({KO_JOINT.get(e.get('tau_joint'), e.get('tau_joint'))})"),
           line("걸을 때 서보 속도(무부하 대비, 가장 빠른 1% 순간)", lambda e: _pct(e.get("w_p99")))]
    return "\n".join(out)


def _gait_table(g: dict, commands: list) -> str:
    out = ["| 명령 | 실제 속도(앞 · 옆 · 돌기) | 한 발 걸음 수(1초) | 두 발 디딤 | 발 높이(mm) | 몸 흔들림(앞뒤 · 좌우, °) | 토크(가장 센 1%) | 넘어짐 |", "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for c in commands:
        r = g.get(c)
        if not r or "vx" not in r:
            continue
        out.append(f"| {c} | {r['vx']:+.2f} · {r['vy']:+.2f} · {r['wz']:+.2f} | {r['hz']:.2f} | {_pct(r['double'])} | {r['lift_mm']:.0f} | ±{r['pitch_sway']:.1f} · ±{r['roll_sway']:.1f} | {_pct(r['tau_p99'])} | {_pct(r['fell'])} |")
    return "\n".join(out)


def fills(S: dict) -> dict:
    """틀의 @@이름@@ 자리에 끼울 글(표 · 숫자). 손으로 쓴 글은 틀에 있다."""
    F = {}
    F["TABLE_SHAPES"] = _set_table(S, ["cad", "box"], {"cad": "실제 모양으로 학습", "box": "상자 모양으로 학습(예전)"})
    F["TABLE_FEET"] = _set_table(S, ["cad", "r0", "f2", "f1"], FOOT_KO)
    if "r2" in S:
        F["TABLE_R2"] = _set_table(S, ["cad", "r0", "r2"], FOOT_KO)
    yk = "ref" if "ref" in S else "ref_box"                      # 잣대: 실제 충돌 모양으로 다시 학습한 것이 있으면 그것과, 없으면 예전의 상자 모양과
    A, B = S["cad"]["eval"], S[yk]["eval"]
    vs = (0.4, 0.5, 0.6)
    gap = sum(_num(A[k], v) - _num(B[k], v) for k in ("push_walk", "push_stand") for v in vs) / 6
    verdict = "**잣대와 같거나 더 잘 버틴다**" if gap <= 0.05 else "잣대와 비슷하다(차이가 학습 간 흔들림 안)" if gap <= 0.10 else "**잣대보다 못 버틴다**"
    both = lambda k: " · ".join(_pct(_num(A[k], v)) for v in vs) + " 대 " + " · ".join(_pct(_num(B[k], v)) for v in vs)
    note = "" if yk == "ref" else " 잣대는 아직 상자 모양으로 학습한 값이다(실제 충돌 모양으로 다시 학습하는 중)."
    F["YARD_LINE"] = (f"{verdict} — 같은 조건(이상적인 서보 · 단계 B)에서 걷는 중 0.4 · 0.5 · 0.6 m/s 밀림에 넘어진 비율이 설계 모델 {both('push_walk')}, 서 있을 때 {both('push_stand')}.{note} "
                      "본 학습의 정책은 더 나쁜 조건(실물 서보)에서 잰 값이라 잣대와 바로 견주지 않는다")
    if yk == "ref":
        F["YARDSTICK"] = ("**잣대(microban 치수의 모델)와 같은 조건으로 견주면** — 둘 다 실제 충돌 모양 · 단계 B 조건 · 두 번씩 학습(맨 오른쪽은 예전의 상자 모양 잣대):\n\n" + _set_table(S, ["cad", "ref", "ref_box"], {"cad": "Mobi v2 설계 모델", "ref": "잣대(실제 충돌 모양)", "ref_box": "잣대(상자 모양, 예전)"}))
    else:
        F["YARDSTICK"] = ("**잣대(microban 치수의 모델)와 견주면** — 단계 B 조건 · 두 번씩 학습. 잣대는 아직 상자 모양으로 학습한 값이다(실제 충돌 모양으로 다시 학습하는 중):\n\n" + _set_table(S, ["cad", "ref_box"], {"cad": "Mobi v2 설계 모델", "ref_box": "잣대(상자 모양)"}))
    if "main" in S:
        M = S["main"]
        rows = ["| 학습 | 0.1 · 0.2 · 0.3 · 0.4 m/s 명령의 속도 | 걷는 중 0.3 · 0.4 · 0.5 · 0.6 m/s 밀림에 넘어진 비율 | 서 있을 때 〃 | 몸짓 중 넘어짐 | 서보 토크(가장 센 1%) | 기준 ①~④ |", "| --- | --- | --- | --- | --- | --- | --- |"]
        for c in M["runs"]:
            pick = " **← 고름**" if c["run"] == M["picked"] else ""
            rows.append(f"| {c['run']}{pick} | " + " · ".join(f"{_num(c['speed'], v):.2f}" for v in (0.1, 0.2, 0.3, 0.4)) + " | " + " · ".join(_pct(_num(c["push_walk"], v)) for v in (0.3, 0.4, 0.5, 0.6))
                        + " | " + " · ".join(_pct(_num(c["push_stand"], v)) for v in (0.3, 0.4, 0.5, 0.6)) + f" | {_pct(max(c['gesture_fell'].values()))} | {_pct(c['tau_p99'])} | {'통과' if c['all'] else '미달: ' + ' · '.join(k for k, v in c['pass'].items() if not v)} |")
        F["MAIN_RUNS"] = "\n".join(rows)
        F["PICKED"] = M["picked"]
        c = next(x for x in M["runs"] if x["run"] == M["picked"])
        F["P_SPEED"] = " · ".join(f"{_num(c['speed'], v):.2f}" for v in (0.1, 0.2, 0.3, 0.4))
        F["P_WALK03"], F["P_STAND03"] = _pct(_num(c["push_walk"], 0.3)), _pct(_num(c["push_stand"], 0.3))
        F["P_WALK05"] = _pct(_num(c["push_walk"], 0.5))
        F["P_GEST"], F["P_TAU"] = _pct(max(c["gesture_fell"].values())), _pct(c["tau_p99"])
        if "e_picked_gait" in S:
            F["MAIN_GAIT"] = _gait_table(S["e_picked_gait"], GAIT_COMMANDS)
    if "policy" in S:
        P = S["policy"]
        k, c = P["cpu"], P["check"]
        F["EXPORT"] = (f"학습 환경에서 걷게 하며 대조했다(`{P['run']}` · `{P['ckpt']}`):\n\n| 대조 | 가장 큰 차 |\n| --- | --- |\n"
                       f"| 내보낸 계산(단정밀도)의 행동 − 같은 가중치의 배정밀도 계산 | {c['action']:.1e} |\n"
                       f"| 내보낸 계산의 행동 − 학습 환경이 GPU에서 낸 행동 | {c['action_gpu']:.1e}(GPU의 행렬 곱이 가수 10비트(TF32)라 생기는 차다 — 행동 1이 0.5 rad이니 0.03°쯤) |\n"
                       f"| 센서 값(각속도 · 중력 방향 · 관절 각 · 속도 · 직전 행동 · 명령 · 몸짓 목표)만으로 다시 만든 관측 − 학습 환경의 관측 | {c['obs']:.1e} |\n"
                       f"| '서기 자세 + 0.5 rad × 행동' − 학습 환경이 서보에 준 목표 | {c['target']:.1e} rad |")
        rows = ["| 명령 | CPU에서의 실제 속도(앞 · 옆 · 돌기) | 가장 크게 기운 각 | 넘어짐 |", "| --- | --- | --- | --- |"]
        for label, r in k["walk"].items():
            rows.append(f"| {label} | {r['vx']:+.2f} · {r['vy']:+.2f} · {r['wz']:+.2f} | {r['tilt_max_deg']:.1f}° | {'넘어짐' if r['fell'] else '없음'} |")
        F["CPU_WALK"] = "\n".join(rows)
        F["CPU_HARD"] = "\n".join(["| 조건(0.2 m/s로 걷는 중 0.3 m/s 밀기, 32번씩) | 넘어진 비율 |", "| --- | --- |"] + [f"| {a} | {_pct(b)} |" for a, b in k["push"].items()])
        n = k["no_imu"]
        F["NOIMU"] = ("정책에 IMU 값을 주지 않고(각속도 0 · 중력 방향은 늘 똑바로 선 값) CPU에서 돌렸다:\n\n| 명령 | 결과 |\n| --- | --- |\n"
                      + "\n".join(f"| {a} | {'**' + format(b['seconds'], '.1f') + '초 만에 넘어짐**' if b['fell'] else '10초 동안 서 있음(가장 크게 기운 각 ' + format(b['tilt_max_deg'], '.1f') + '°)'} |" for a, b in n.items())
                      + "\n\n넓은 평발이라 가만히 서 있는 것은 되지만, 걸으려면 IMU가 꼭 있어야 한다.")
    if "cpu_pushes" in S and "main" in S:
        c = next(x for x in S["main"]["runs"] if x["run"] == S["main"]["picked"])
        R = S["cpu_pushes"]
        F["CPU_PUSH"] = "\n".join(["| 같은 밀림 시험 | 걷는 중 0.3 · 0.4 · 0.5 · 0.6 m/s | 서 있을 때 〃 |", "| --- | --- | --- |",
                                   "| 학습 환경(GPU · MuJoCo Warp, 512번씩) | " + " · ".join(_pct(_num(c["push_walk"], v)) for v in PUSH) + " | " + " · ".join(_pct(_num(c["push_stand"], v)) for v in PUSH) + " |",
                                   f"| CPU 물리(MuJoCo, 보드와 같은 계산, {R['n']}번씩) | " + " · ".join(_pct(R["push_walk"][v]) for v in PUSH) + " | " + " · ".join(_pct(R["push_stand"][v]) for v in PUSH) + " |"])
    if "sensitivity" in S:
        from sim.v2 import sensitivity as sn
        F["SENS_TABLE"] = sn.table(S["sensitivity"])
        R = {k: {float(x): r["fell"] for x, r in v["rows"].items()} for k, v in S["sensitivity"]["sweeps"].items()}
        F["S_LAG50"], F["S_LAG70"] = _pct(R["lag"][50.0]), _pct(R["lag"][70.0])
        F["S_IMU4"] = _pct(max(R["imu_pitch"][-4.0], R["imu_pitch"][4.0], R["imu_roll"][4.0]))
        F["S_IMU6"] = _pct(max(R["imu_pitch"][-6.0], R["imu_pitch"][6.0], R["imu_roll"][6.0]))
        F["S_GYRO10"], F["S_ENC4"], F["S_VOLT60"] = _pct(R["gyro"][10.0]), _pct(R["enc"][4.0]), _pct(R["volts"][6.0])
        F["S_ENC2"] = _pct(R["enc"][2.0])
    if all(k in S for k in ("sensitivity", "sensitivity_pilot", "cpu_pushes", "cpu_pushes_pilot_new")):
        A = {k: {float(x): r["fell"] for x, r in v["rows"].items()} for k, v in S["sensitivity_pilot"]["sweeps"].items()}
        B = {k: {float(x): r["fell"] for x, r in v["rows"].items()} for k, v in S["sensitivity"]["sweeps"].items()}
        two = lambda R, key, a, b: f"{_pct(R[key][a])} · {_pct(R[key][b])}"
        worst = lambda R, key, a: _pct(max(R[key][a], R[key][-a]))
        pw = lambda R, key: " · ".join(_pct(R[key][v]) for v in PUSH)
        F["SENS_COMPARE"] = "\n".join([
            "| 0.2 m/s로 걷는 중 0.3 m/s 밀림에 넘어진 비율 | IMU 오차를 겪지 않고 배운 시험 정책(e3) | 본 학습의 정책 |", "| --- | --- | --- |",
            f"| IMU가 앞뒤로 4° · 6° 기울어 달림(나쁜 쪽) | {worst(A, 'imu_pitch', 4.0)} · {worst(A, 'imu_pitch', 6.0)} | {worst(B, 'imu_pitch', 4.0)} · {worst(B, 'imu_pitch', 6.0)} |",
            f"| IMU가 좌우로 4° · 6° 기울어 달림 | {two(A, 'imu_roll', 4.0, 6.0)} | {two(B, 'imu_roll', 4.0, 6.0)} |",
            f"| 자이로 치우침 5 · 10°/s | {two(A, 'gyro', 5.0, 10.0)} | {two(B, 'gyro', 5.0, 10.0)} |",
            f"| 배터리 6.0 V(학습 범위 아래) | {_pct(A['volts'][6.0])} | {_pct(B['volts'][6.0])} |",
            f"| 같은 밀림 시험(발 마찰 0.3~1.2 · IMU ±3° · 자이로 ±2.9°/s를 무작위로, 256번씩) — 걷는 중 0.3 · 0.4 · 0.5 · 0.6 m/s | {pw(S['cpu_pushes_pilot_new'], 'push_walk')} | {pw(S['cpu_pushes'], 'push_walk')} |",
            f"| 〃 — 서 있을 때 | {pw(S['cpu_pushes_pilot_new'], 'push_stand')} | {pw(S['cpu_pushes'], 'push_stand')} |"])
    if "levers" in S:
        F["L_LAG10"], F["L_LAG35"] = _pct(S["levers"]["rows"]["명령 지연만 10 ms로"]["0.5"]), _pct(S["levers"]["rows"]["명령 지연만 35 ms로"]["0.5"])
        F["LEVERS"] = "\n".join(["| 걷는 중 밀림 시험(256번씩) — 조건 하나만 고정 | 0.4 · 0.5 m/s 밀림에 넘어진 비율 |", "| --- | --- |"]
                                 + [f"| {a} | " + " · ".join(_pct(x) for x in row.values()) + " |" for a, row in S["levers"]["rows"].items()])
    return F


def write(S: dict | None = None) -> Path:
    """요약 파일 → 보고서. 틀에 남은 @@이름@@이 있으면(끼울 값이 없으면) 그 이름을 알리고 멈춘다(파일은 써 둔다)."""
    import re
    S = S or json.loads((DOC / "summary.json").read_text(encoding="utf-8"))
    text = TEXT.read_text(encoding="utf-8")
    for k, v in fills(S).items():
        text = text.replace(f"@@{k}@@", v)
    left = sorted(set(re.findall(r"@@[A-Z_0-9]+@@", text)))
    out = DOC.parent / "v2_walk.md"
    out.write_text(text, encoding="utf-8")
    if left:
        raise SystemExit(f"보고서에 채우지 못한 자리가 남았다: {left} → {out}")
    return out


def main():
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "write":
        print(write())
        return
    S = collect()
    DOC.mkdir(parents=True, exist_ok=True)
    # 본 학습: 씨앗마다의 통과 기준, 고른 정책, 내보낸 정책의 CPU 확인
    main_runs = [f"D_s{k}_e" for k in SETS["e"][1] if (RL / f"D_s{k}_e" / "eval.json").exists() and (RL / f"D_s{k}_e" / "gait.json").exists()]
    if main_runs:
        C = [criteria(r) for r in main_runs]
        ok = [c for c in C if c["all"]] or C
        S["main"] = {"runs": C, "picked": min(ok, key=lambda c: c["score"])["run"]}
        S["e_picked_gait"] = compare.gait("e", "D", (int(S["main"]["picked"].split("_s")[1].split("_")[0]),))
    if (POLICY / "policy.json").exists():
        spec = json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))
        S["policy"] = {"run": spec["run"], "ckpt": spec["ckpt"], "check": spec["check"], "cpu": cpu_checks(POLICY)}
    for name in ("sensitivity", "cpu_pushes", "levers", "sensitivity_pilot", "cpu_pushes_pilot", "cpu_pushes_pilot_new", "levers_pilot"):
        if (DOC / f"{name}.json").exists():
            S[name] = json.loads((DOC / f"{name}.json").read_text(encoding="utf-8"))
    (DOC / "summary.json").write_text(json.dumps(S, indent=1, ensure_ascii=False), encoding="utf-8")
    print(tables(S))
    if "main" in S:
        print("### 본 학습 — 통과 기준\n")
        for c in S["main"]["runs"]:
            print(f"- {c['run']}: {'통과' if c['all'] else '미달'} {c['pass']} | 0.4 · 0.5 m/s 밀림(걷는 중 · 서서) {100 * c['push_walk'][0.4]:.0f} · {100 * c['push_walk'][0.5]:.0f} · {100 * c['push_stand'][0.4]:.0f} · {100 * c['push_stand'][0.5]:.0f}% | 토크 {100 * c['tau_p99']:.0f}%")
        print(f"- 고른 것: {S['main']['picked']}")
    if "policy" in S:
        k = S["policy"]["cpu"]
        print("\n### 내보낸 정책 — CPU 확인\n")
        print("- 걷기:", {a: (round(b["vx"], 2), round(b["vy"], 2), round(b["wz"], 2), b["fell"]) for a, b in k["walk"].items()})
        print("- 0.3 m/s 밀림에 넘어진 비율:", {a: f"{100 * b:.0f}%" for a, b in k["push"].items()}, "→", "통과" if k["pass"] else "미달")
        print("- IMU 없이:", k["no_imu"])
    print(f"→ {DOC / 'summary.json'} (묶음 {', '.join(S)})")


if __name__ == "__main__":
    main()
