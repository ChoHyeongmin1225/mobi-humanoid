"""v2 견고성 다듬기와 새 정책 보고서(docs/reports/v2_robust.md) — 단계 E 보고서(v2_walk.md, 12-10 낮의 기록) 다음 일. 숫자는 모두 파일에서 온다.

    python -m sim.v2.robust_report pick     # 다리 보강 뒤 다시 배운 실행(D_s*_ezb) 가운데 고를 것을 알려 준다(내보내기 전에)
    python -m sim.v2.robust_report          # 모으기: 결과 파일 → docs/reports/v2_robust/summary.json(고른 정책 · CPU 확인 포함, 2분쯤)
    python -m sim.v2.robust_report write    # summary.json + 틀(robust_report_text.md) → docs/reports/v2_robust.md

읽는 것(모두 docs/reports/v2_robust/ — 비교 결과는 같은 씨앗 · 같은 조건의 CPU 밀림 시험, `sim.v2.sensitivity --pushes 512`):
- ew_<정책>_{narrow,wide,sweep}.json: 서보 쪽을 넓게 흔든 판(스스로 정한 것 195 → 201, 채택 안 함)
- play_*.json: 관절 놀이(200 ①)
- ez_<정책>_{narrow,enc3,sweep}.json: 영점 오차를 넓게 배운 판(198 → 203, 채택)
- ezb_<정책>_{narrow,enc3}.json: 다리 보강(202) 뒤 새 모양으로 다시 배운 여섯(out/v2/ezb_cmp/에서 옮긴 것)
- ezb_<정책>_{narrow,enc3}_f512.json: 새로 뽑은 밀림(512~1023번)으로 다시 잰 것 — 옛 모양의 후보를 고를지 가리는 확인(204)
- sensitivity.json: 보드에 올린 정책의 하나씩 훑기(`sim.v2.sensitivity software/sim/v2/policy --out …`)
- out/v2/rl/D_s*_ezb/{eval,gait}.json(학습 환경의 평가 — 통과 기준 ①~④), 옛 모양의 후보는 새 모양에서 다시 잰 out/v2/rl/D_s1_ez/{eval_nb,gait_nb}.json,
  hardware/cad/v2/strength.json, software/sim/v2/model_cad.json
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

from sim.v2 import walk_report as wr

ROOT = Path(__file__).resolve().parents[3]
DOC = ROOT / "docs" / "reports" / "v2_robust"
OUT = DOC.parent / "v2_robust.md"
TEXT = Path(__file__).with_name("robust_report_text.md")
POLICY = wr.POLICY
RL = wr.RL
PUSH = ("0.3", "0.4", "0.5", "0.6")
EZB = tuple(range(1, 7))
OLD = {"D_s1_ez": "old_ez1"}        # 옛 모양에서 배운 후보(스스로 정한 것 204) — 실행 이름 → 비교 결과의 이름
NB = ("eval_nb", "gait_nb")          # 그 후보를 새 모양의 학습 환경에서 다시 잰 파일(evaluate · gait의 --name)


def _j(name: str):
    p = DOC / f"{name}.json"
    return json.loads(p.read_text(encoding="utf-8")) if p.exists() else None


def _cells(R: dict) -> list:
    return [R[g][k] for g in ("push_walk", "push_stand") for k in sorted(R[g], key=float)]


def _mean(R: dict) -> float:
    c = _cells(R)
    return 100.0 * sum(c) / len(c)


def _pair(prefix: str, names: list, conds: tuple) -> dict:
    out = {}
    for n in names:
        R = {c: _j(f"{prefix}_{n}_{c}") for c in conds}
        if all(R.values()):
            out[n] = R
    return out


def ezb_runs() -> list:
    return [f"D_s{k}_ezb" for k in EZB if (RL / f"D_s{k}_ezb" / "eval.json").exists() and (RL / f"D_s{k}_ezb" / "gait.json").exists()]


def cmp_key(run: str) -> str:
    """실행 이름 → 비교 결과(ezb_<이름>_*.json)의 이름."""
    return OLD.get(run) or "ezb" + run.split("_s")[1].split("_")[0]


def candidates() -> list:
    """통과 기준 ①~④의 표: 새 모양의 실행들 + 새 모양에서 다시 잰 옛 모양의 후보(old_shape)."""
    C = [wr.criteria(r) for r in ezb_runs()]
    for run in OLD:
        if all((RL / run / f"{n}.json").exists() for n in NB):
            C.append({**wr.criteria(run, *NB), "old_shape": True})
    return C


def _sum(R: dict, suffix: str = "") -> float:
    return _mean(R["narrow" + suffix]) + _mean(R["enc3" + suffix])


def pick(C: list, cmp: dict, confirm: dict | None = None) -> tuple:
    """고르는 법(미리 정한 것 — 203): 통과 기준 ①~④를 넘은 새 모양의 실행 가운데 같은 CPU 시험(본 학습 조건 + 영점 오차 3°)의 넘어진 비율 평균의 합이 가장 작은 것.
    비교 결과가 없는 실행은 학습 환경의 점수(0.4 · 0.5 m/s 밀림의 넘어짐 합)로만 본다 — 그때는 비교가 있는 실행보다 뒤다.
    옛 모양의 후보(204 — 결과를 보기 전에 정한 것): 새 모양에서 ①~④를 넘고, 그 합이 더 작고, 새로 뽑은 밀림(confirm: *_f512)으로 다시 재어도
    합이 더 작을 때만 그것을 고른다. 다시 잰 것이 없으면 고르지 않는다."""
    def key(c):
        k = cmp_key(c["run"])
        if k in cmp:
            return (0, _sum(cmp[k]), c["score"])
        return (1, 0.0, c["score"])
    new = [c for c in C if not c.get("old_shape")]
    ok = [c for c in new if c["all"]] or new
    best = min(ok, key=key)
    confirm = confirm or {}
    for c in sorted((c for c in C if c.get("old_shape") and c["all"]), key=key):
        a, b = confirm.get(cmp_key(c["run"])), confirm.get(cmp_key(best["run"]))
        if key(c) < key(best) and a and b and _sum(a, "_f512") < _sum(b, "_f512"):
            best = c
    return best["run"], key(best)


def _confirm() -> dict:
    return _pair("ezb", list(OLD.values()) + [f"ezb{k}" for k in EZB], ("narrow_f512", "enc3_f512"))


def collect() -> dict:
    S = {"ew": _pair("ew", ["cur", "ew1", "ew2", "ew3"], ("narrow", "wide")), "ew_e4000": _pair("ew", ["e4000"], ("narrow", "wide")).get("e4000"),
         "ew_sweep": {n: _j(f"ew_{n}_sweep") for n in ("cur", "ew1", "ew2", "ew3") if _j(f"ew_{n}_sweep")},
         "play": {"sweep": _j("play_sweep_play"), "sweep_fair": _j("play_sweep_play_substeps10"), "calm": _j("play_calm"),
                  "pushes": {k: _j(f"play_pushes_{k}") for k in ("play0", "play0_substeps10", "play0.5", "play0.5_seen", "play1.0", "play1.0_seen") if _j(f"play_pushes_{k}")}},
         "ez": _pair("ez", ["cur", "ez1", "ez2", "ez3"], ("narrow", "enc3")),
         "ez_sweep": {n: _j(f"ez_{n}_sweep") for n in ("cur", "ez1", "ez2", "ez3") if _j(f"ez_{n}_sweep")},
         "ezb_cmp": _pair("ezb", ["old_e", "old_ez1"] + [f"ezb{k}" for k in EZB], ("narrow", "enc3")), "ezb_confirm": _confirm()}
    C = candidates()
    if C:
        run, key = pick(C, S["ezb_cmp"], S["ezb_confirm"])
        S["main"] = {"runs": C, "picked": run, "pick_key": list(key)}
    if (POLICY / "policy.json").exists():
        spec = json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))
        S["policy"] = {"run": spec["run"], "ckpt": spec["ckpt"], "check": spec["check"], "trained_with": spec["trained_with"], "cpu": wr.cpu_checks(POLICY)}
    if _j("sensitivity"):
        S["sensitivity"] = _j("sensitivity")
    S["firmware"] = {k: _j(name) for k, name in (("now", "firmware"), ("old", "firmware_D_s3_e")) if _j(name)}
    D = json.loads((ROOT / "hardware" / "cad" / "v2" / "strength.json").read_text(encoding="utf-8"))
    S["strength"] = {"targets": D["targets"], "mass_g": D["mass_g"]}
    S["mass_kg"] = json.loads((ROOT / "software" / "sim" / "v2" / "model_cad.json").read_text(encoding="utf-8"))["total_mass"]
    return S


# ---------------------------------------------------------------- 표
def _p(x: float) -> str:
    return f"{100.0 * x:.0f}"


def _cmp_table(rows: list, conds: tuple, names: dict) -> str:
    """정책마다: 조건 둘의 걷는 중 · 서서 0.3~0.6 m/s 밀림에 넘어진 비율(%)과 평균."""
    head = "| 정책 | " + " | ".join(f"{names[c]}: 걷는 중 | 서서 | 평균" for c in conds) + " |"
    L = [head, "| --- | " + " | ".join("--- | --- | ---" for _ in conds) + " |"]
    for label, R in rows:
        L.append(f"| {label} | " + " | ".join(f"{' · '.join(_p(R[c]['push_walk'][k]) for k in PUSH)} | {' · '.join(_p(R[c]['push_stand'][k]) for k in PUSH)} | {_mean(R[c]):.1f}" for c in conds) + " |")
    return "\n".join(L)


def _sweep_row(Sw: dict, key: str) -> str:
    rows = Sw["sweeps"][key]["rows"]
    return " · ".join(f"{v} → {_p(r['fell'])}%({r['vx']:.2f})" for v, r in rows.items())


def _crit_table(C: list, picked: str | None) -> str:
    L = ["| 실행 | 통과 기준 ①~④ | 속도(0.1 · 0.2 · 0.3 · 0.4 m/s 명령) | 걷는 중 밀림 0.3 · 0.4 · 0.5 · 0.6 m/s | 서서 | 서보 토크(상한 대비, 가장 센 1%) |",
         "| --- | --- | --- | --- | --- | --- |"]
    for c in C:
        mark = "**" if c["run"] == picked else ""
        name = f"{c['run']}(옛 모양에서 배움 — 새 모양에서 다시 잼)" if c.get("old_shape") else c["run"]
        L.append(f"| {mark}{name}{mark} | {'통과' if c['all'] else '미달 — ' + ', '.join(k for k, v in c['pass'].items() if not v)} | "
                 f"{' · '.join(f'{c['speed'][k]:.2f}' for k in ('0.1', '0.2', '0.3', '0.4'))} | {' · '.join(_p(c['push_walk'][k]) for k in PUSH)} | "
                 f"{' · '.join(_p(c['push_stand'][k]) for k in PUSH)} | {_p(c['tau_p99'])}% |")
    return "\n".join(L)


FW_ROWS = (   # (시험, 값을 글로) — 값은 sim.v2.fw.record가 시험에서 받아 둔 것
    ("붙들고 세운 뒤 손을 놓고 5초 — 가장 크게 기운 각", lambda v: f"{v['stand_tilt_deg']:.1f}°"),
    ("0.2 m/s 걷기 8초(고개를 좌우 30°로 돌리며) — 앞 속도 · 가장 크게 기운 각", lambda v: f"{v['walk_vx']:.3f} m/s · {v['walk_tilt_deg']:.1f}°"),
    ("걷는 중 옆으로 0.3 m/s 밀기 — 넘어짐 판정 · 가장 크게 기운 각", lambda v: f"{'있음' if v['push03_fallen'] else '없음'} · {v['push03_tilt_deg']:.1f}°"),
    ("세게 밀기(1.2 m/s — 옆 · 앞) — 넘어짐 판정까지", lambda v: f"{v['hard_push_side_s']:.2f} · {v['hard_push_front_s']:.2f}초"),
    ("앉기 — 몸통 피치(앞 +) · 몸통 높이", lambda v: f"{v['sit_pitch_deg']:+.1f}° · {v['sit_height_mm']:.0f} mm"),
    ("앉은 채 끄기 — 힘을 빼면", lambda v: f"{v['off_from_sit']} 눕는다(몸통 높이 {v['off_height_mm']:.0f} mm)" if v["off_from_sit"] in ("뒤로", "앞으로", "옆으로") else v["off_from_sit"]),
    ("서보 전원이 3초 늦게 — 서기를 받기까지 · 그 뒤 0.2 m/s 걷기", lambda v: f"{v['late_ready_s']:.2f}초 · {v['late_walk_vx']:.3f} m/s"),
    ("추정 IMU(2° 기울어 달림)로 걷기 — 앞 속도 · 중력 방향 오차 RMS · 최대", lambda v: f"{v['imu_est_vx']:.3f} m/s · {v['imu_err_rms_deg']:.2f}° · {v['imu_err_max_deg']:.2f}°"),
    ("반정밀도 가중치 — 단정밀도 정책과 서보 목표 각 차(무작위 관측 · 걷는 동안)", lambda v: f"{v['half_vs_f32_random_deg']:.4f}° · {v['cpp_vs_f32_deg']:.4f}°"),
    ("한 주기: 서보 읽기 시작 → 목표 쓰기 끝(정책 계산 8 ms 가정)", lambda v: f"{v['lat_max_ms']:.2f} ms, 20 ms를 넘은 주기 {v['overruns']}"),
)


def _fw_table(FW: dict) -> str:
    now, old = FW["now"], FW.get("old")
    cols = ([f"단계 E의 정책 {old['policy']}(새 모양)"] if old else []) + [f"**지금 정책 {now['policy']}**"]
    L = ["| 시험 | " + " | ".join(cols) + " |", "| --- | " + " | ".join("---" for _ in cols) + " |"]
    for label, fn in FW_ROWS:
        L.append(f"| {label} | " + " | ".join(([fn(old["values"])] if old else []) + [fn(now["values"])]) + " |")
    return "\n".join(L)


def fills(S: dict) -> dict:
    F = {}
    none = "(아직 없음)"
    ew = S["ew"]
    labels = {"cur": "지금 정책 D_s3_e(6,000번)", "ew1": "넓힌 판 1", "ew2": "넓힌 판 2", "ew3": "넓힌 판 3"}
    rows = [(labels[k], ew[k]) for k in ("cur", "ew1", "ew2", "ew3") if k in ew]
    if S.get("ew_e4000"):
        rows.insert(1, ("D_s3_e의 4,000번째 시점", S["ew_e4000"]))
    F["T_EW"] = _cmp_table(rows, ("narrow", "wide"), {"narrow": "본 학습 조건", "wide": "넓힌 조건"})
    F["EW_KP"] = " · ".join(f"{labels[k]}: {_sweep_row(v, 'kp')}" for k, v in S["ew_sweep"].items())
    P = S["play"]
    sw = P["sweep"]["sweeps"]
    F["T_PLAY_SWEEP"] = "\n".join(["| 놀이(전체 °) | " + " | ".join(sw["play"]["rows"]) + " |", "| --- | " + " | ".join("---" for _ in sw["play"]["rows"]) + " |",
                                   "| 엔코더가 놀이를 못 본다(부품 · 나사 자리의 헐거움) | " + " | ".join(f"{_p(r['fell'])}%({r['vx']:.2f})" for r in sw["play"]["rows"].values()) + " |",
                                   "| 엔코더가 놀이를 본다(기어 백래시) | " + " | ".join(f"{_p(r['fell'])}%({r['vx']:.2f})" for r in sw["play_seen"]["rows"].values()) + " |"])
    pu = P["pushes"]
    prow = [("놀이 없음(물리 0.5 ms — 아래와 같은 바탕)", "play0_substeps10"), ("0.5° · 못 본다", "play0.5"), ("0.5° · 본다", "play0.5_seen"), ("1° · 못 본다", "play1.0"), ("1° · 본다", "play1.0_seen")]
    F["T_PLAY_PUSH"] = "\n".join(["| 놀이 | 걷는 중 0.3 · 0.4 · 0.5 · 0.6 m/s | 서서 |", "| --- | --- | --- |"] +
                                 [f"| {a} | {' · '.join(_p(pu[k]['push_walk'][x]) for x in PUSH)} | {' · '.join(_p(pu[k]['push_stand'][x]) for x in PUSH)} |" for a, k in prow if k in pu])
    calm = P["calm"]["rows"]
    L = ["| 놀이 | 엔코더 | 서기: 가장 크게 기운 각(°) · 다리 관절 속도 RMS(rad/s) | 걷기 0.1 · 0.2 · 0.3 m/s: 속도(m/s) · 가장 크게 기운 각(°) | 넘어짐 |", "| --- | --- | --- | --- | --- |"]
    for enc, deg in sorted({(r["encoder"], r["play_deg"]) for r in calm}, key=lambda x: (x[1], x[0])):
        rs = {r["vx_cmd"]: r for r in calm if r["encoder"] == enc and r["play_deg"] == deg}
        st = rs.get(0.0)
        L.append(f"| {deg:g}° | {'못 본다' if enc == 'hidden' else '본다'} | {st['tilt_max_deg']:.1f} · {st['qd_rms']:.4f} | "
                 + " · ".join(f"{rs[v]['vx']:.2f} · {rs[v]['tilt_max_deg']:.1f}" for v in (0.1, 0.2, 0.3) if v in rs) + f" | {'있음' if any(r['fell'] for r in rs.values()) else '없음'} |")
    F["T_PLAY_CALM"] = "\n".join(L)
    ez = S["ez"]
    zl = {"cur": "지금 정책 D_s3_e", "ez1": "영점 판 1(D_s1_ez)", "ez2": "영점 판 2(D_s2_ez)", "ez3": "영점 판 3(D_s3_ez)"}
    F["T_EZ"] = _cmp_table([(zl[k], ez[k]) for k in ("cur", "ez1", "ez2", "ez3") if k in ez], ("narrow", "enc3"), {"narrow": "본 학습 조건", "enc3": "영점 오차 3°"})
    F["T_EZ_SWEEP"] = "\n".join(["| 정책 | 서보 영점 오차(±°) → 넘어짐(속도) | 명령 지연(ms) → 넘어짐(속도) |", "| --- | --- | --- |"] +
                                [f"| {zl[k]} | {_sweep_row(v, 'enc')} | {_sweep_row(v, 'lag')} |" for k, v in S["ez_sweep"].items()])
    C = (S.get("main") or {}).get("runs") or []
    picked = (S.get("main") or {}).get("picked")
    F["T_EZB_CRIT"] = _crit_table(C, picked) if C else none
    cm = S["ezb_cmp"]
    bl = {"old_e": "옛 모양에서 배운 D_s3_e(단계 E의 정책)", "old_ez1": "옛 모양에서 배운 D_s1_ez", **{f"ezb{k}": f"새 모양 D_s{k}_ezb" for k in EZB}}
    F["T_EZB_CMP"] = _cmp_table([(("**" + bl[k] + "**") if picked and k == cmp_key(picked) else bl[k], cm[k]) for k in bl if k in cm],
                                ("narrow", "enc3"), {"narrow": "본 학습 조건", "enc3": "영점 오차 3°"}) if cm else none
    cf = S.get("ezb_confirm") or {}
    F["T_EZB_CONFIRM"] = _cmp_table([(("**" + bl[k] + "**") if picked and k == cmp_key(picked) else bl[k], cf[k]) for k in bl if k in cf],
                                    ("narrow_f512", "enc3_f512"), {"narrow_f512": "새 밀림 · 본 학습 조건", "enc3_f512": "새 밀림 · 영점 오차 3°"}) if cf else none
    Cn = [c for c in C if not c.get("old_shape")]
    F["N_EZB"] = str(len(Cn)) if Cn else "여섯"
    F["N_PASS"] = str(sum(c["all"] for c in Cn)) if Cn else none
    F["PICK_203"] = pick(Cn, cm)[0] if Cn else none                      # 옛 모양 후보 없이(미리 정한 203의 고르는 법)
    sums = [_sum(cm[k]) for k in bl if k in cm and k != "old_e"]
    F["EZB_SUM_RANGE"] = f"{min(sums):.1f}~{max(sums):.1f}" if sums else none
    old_pick = any(c.get("old_shape") and c["run"] == picked for c in C)
    F["PICK_WHY"] = (f"다리 보강 뒤 새 모양에서 {F['N_EZB']}번 다시 배운 것들보다, 보강 전 모양에서 배운 이것이 새 모양의 시험에서 덜 넘어졌다(스스로 정한 것 204)" if old_pick
                     else f"다리를 보강한 새 모양에서 다시 배운 {F['N_EZB']}번 가운데 고른 것")
    F["PICKED"] = picked or none
    pol = S.get("policy") or {}
    F["POLICY_RUN"] = pol.get("run", none)
    pc = next((c for c in C if c["run"] == picked), None)
    F["NEW_SPEED"] = " · ".join(f"{pc['speed'][k]:.2f}" for k in ("0.1", "0.2", "0.3", "0.4")) if pc else none
    F["NEW_WALK"] = " · ".join(_p(pc["push_walk"][k]) + "%" for k in PUSH) if pc else none
    F["NEW_STAND"] = " · ".join(_p(pc["push_stand"][k]) + "%" for k in PUSH) if pc else none
    ko = cmp_key(picked) if picked else None
    if picked and ko in cm and "old_e" in cm:
        F["NEW_VS_OLD"] = (f"같은 CPU 시험(새 모양)에서 넘어진 비율의 평균이 본 학습 조건 {_mean(cm['old_e']['narrow']):.1f}% → {_mean(cm[ko]['narrow']):.1f}%, "
                           f"영점 오차 3° {_mean(cm['old_e']['enc3']):.1f}% → {_mean(cm[ko]['enc3']):.1f}%")
    else:
        F["NEW_VS_OLD"] = none
    cpu = pol.get("cpu")
    if cpu:
        L = ["| 확인 | 결과 |", "| --- | --- |"]
        for label, r in cpu["walk"].items():
            L.append(f"| {label} 10초 | 앞 {r['vx']:+.2f} · 옆 {r['vy']:+.2f} m/s · 돌기 {r['wz']:+.2f} rad/s · 가장 크게 기운 각 {r['tilt_max_deg']:.1f}° · {'넘어짐' if r['fell'] else '넘어지지 않음'} |")
        for label, x in cpu["push"].items():
            L.append(f"| 0.2 m/s로 걷다가 0.3 m/s 밀림(32번) — {label} | {_p(x)}% 넘어짐 |")
        L.append(f"| IMU 없이(각속도 0 · 중력 방향 고정) | 서기: {'넘어짐' if cpu['no_imu']['서기']['fell'] else '선다'} · 앞 0.2: {cpu['no_imu']['앞 0.2']['seconds']:.1f}초 만에 {'넘어짐' if cpu['no_imu']['앞 0.2']['fell'] else '버팀'} |")
        F["T_NEW_CPU"] = "\n".join(L)
        F["CPU_PASS"] = "통과" if cpu["pass"] else "미달"
    else:
        F["T_NEW_CPU"], F["CPU_PASS"] = none, none
    sens = S.get("sensitivity")
    if sens:
        L = ["| 바꾼 것 | 값 → 넘어진 비율(걷는 속도 m/s) | 학습 때 흔든 범위 |", "| --- | --- | --- |"]
        for k, v in sens["sweeps"].items():
            tr = v.get("trained")
            L.append(f"| {v['label']} | {_sweep_row(sens, k)} | {('~'.join(f'{x:g}' for x in tr)) if tr else '흔들지 않음'} |")
        F["T_NEW_SENS"] = "\n".join(L)
    else:
        F["T_NEW_SENS"] = none
    F["T_FW"] = _fw_table(S.get("firmware") or {}) if (S.get("firmware") or {}).get("now") else none
    tw = pol.get("trained_with") or {}
    F["ENC_DEG"] = f"{57.2958 * float(tw.get('encoder_bias_rad', 0.05)):.1f}"
    st = S["strength"]["targets"]
    F["FLEX_TYP"], F["FLEX_PEAK"] = f"{st['flex']['typical']:.2g}", f"{st['flex']['peak']:.2g}"
    names = {"hip_yoke": "고관절 요크", "hip_block": "고관절 덩어리", "femur": "허벅지", "tibia": "정강이", "ankle_block": "발목 덩어리", "foot": "발"}
    sh = sorted({(p, w) for p, w, *_rest in st.get("short") or []})
    mode = {"thread": "나사산", "bearing": "구멍 벽 누름", "tearout": "가장자리 찢김", "pull_through": "머리 뚫림"}
    def where(p, w):
        label, m = w.rsplit(" ", 1) if w.rsplit(" ", 1)[-1] in mode else (w, None)
        return f"{names.get(p, p)} {label}" + (f"의 {mode[m]}" if m else "")
    F["STR_SHORT"] = (f"알려진 {len(sh)}곳(" + " · ".join(where(p, w) for p, w in sh) + ")") if sh else "없음"
    F["MASS_G"] = f"{1000 * S['mass_kg']:,.0f}"
    return F


def write(S: dict | None = None) -> Path:
    S = S or json.loads((DOC / "summary.json").read_text(encoding="utf-8"))
    text = TEXT.read_text(encoding="utf-8")
    for k, v in fills(S).items():
        text = text.replace(f"@@{k}@@", v)
    left = sorted(set(re.findall(r"@@[A-Z_0-9]+@@", text)))
    OUT.write_text(text, encoding="utf-8")
    if left:
        raise SystemExit(f"보고서에 채우지 못한 자리가 남았다: {left} → {OUT}")
    return OUT


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "collect"
    if what == "write":
        print(write())
        return
    if what == "pick":
        C = candidates()
        cmp = _pair("ezb", list(OLD.values()) + [f"ezb{k}" for k in EZB], ("narrow", "enc3"))
        cf = _confirm()
        for c in C:
            k = cmp_key(c["run"])
            extra = f" | CPU 평균 본 학습 {_mean(cmp[k]['narrow']):.1f}% · 영점 3° {_mean(cmp[k]['enc3']):.1f}%" if k in cmp else ""
            extra += f" | 새 밀림 합 {_sum(cf[k], '_f512'):.1f}" if k in cf else ""
            print(f"{c['run']}{'(옛 모양)' if c.get('old_shape') else ''}: {'통과' if c['all'] else '미달'} | 점수 {c['score']:.3f}{extra}")
        print("고른 것:", pick(C, cmp, cf)[0] if C else "(실행 없음)")
        return
    S = collect()
    (DOC / "summary.json").write_text(json.dumps(S, indent=1, ensure_ascii=False), encoding="utf-8")
    print(DOC / "summary.json", "| 고른 것:", (S.get("main") or {}).get("picked"), "| 보드의 정책:", (S.get("policy") or {}).get("run"))


if __name__ == "__main__":
    main()
