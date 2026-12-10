"""v2: 내보낸 걷기 정책이 실물 쪽 오차에 얼마나 버티는지 CPU에서 훑는다 — 학습 때 흔든 범위의 안과 밖.

    python -m sim.v2.sensitivity software/sim/v2/policy [--jobs 8] [--out docs/reports/v2_walk/sensitivity.json]

값 하나만 바꾸고 나머지는 가운데 값(지연 20 ms · 마찰 배율 0.9 · 7.4 V · 바닥 마찰 1.0)으로 둔다. 조건마다 32번: 0.2 m/s로 걷는 중에 0.3 m/s 밀기를 네 방향(앞 · 뒤 · 왼 · 오른) ×
걸음의 여덟 시점(4초부터 0.09초 간격)에 넣고 4초를 더 본다. 적는 값: 넘어진 비율, 밀기 전의 걷는 속도.
학습 환경(GPU)을 쓰지 않는다 — `sim.v2.cpu_walk`의 물리(한 대씩, 흔드는 값 고정)다. 그래서 학습 환경의 평가(벌마다 무작위)와 숫자가 똑같지는 않다.

관절 유격(학습 환경에 없다 — `cpu_walk`의 `play_deg`): 훑기 `--only play play_seen`(엔코더가 유격 앞 · 뒤), 밀림 시험 `--pushes N --play 1.0 [--play-seen]`,
밀지 않고 20초 걷기 · 서기의 떨림 `--calm 0 0.5 1 2`. 유격을 켜면 물리를 0.5 ms로 잘게 푼다 — 그 효과만 따로 보려면 `--base substeps=10` · `--substeps 10`(유격 0).
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
from pathlib import Path

PUSH, CMD = 0.3, (0.2, 0.0, 0.0)
DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))
SWEEPS = {
    "lag": ("명령 지연(ms)", [1, 2, 4, 7, 10, 14], lambda v: {"lag": v}, lambda v: 5 * v, None),
    "load": ("부하 비례 마찰(배)", [0.3, 0.6, 0.9, 1.2, 1.5, 2.0], lambda v: {"load": v}, lambda v: v, None),
    "volts": ("배터리 전압(V)", [6.0, 6.4, 7.0, 7.4, 8.2], lambda v: {"volts": v}, lambda v: v, None),
    "floor": ("발 – 바닥 마찰 계수", [0.2, 0.3, 0.5, 0.7, 1.0], lambda v: {"floor": v}, lambda v: v, None),
    "imu_pitch": ("IMU가 앞뒤로 기울어 달린 각(°)", [-6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0], lambda v: {"imu_tilt_deg": (v, 0.0)}, lambda v: v, None),
    "imu_roll": ("IMU가 좌우로 기울어 달린 각(°)", [0.0, 2.0, 4.0, 6.0], lambda v: {"imu_tilt_deg": (0.0, v)}, lambda v: v, None),
    "enc": ("서보 영점 오차(±°)", [0.0, 0.86, 2.0, 3.0, 4.0, 6.0], lambda v: {"enc_bias_deg": v}, lambda v: v, (0.0, 0.86)),
    "gyro": ("자이로 치우침(°/s, 세 축 모두)", [0.0, 2.0, 5.0, 10.0], lambda v: {"gyro_bias": (0.01745 * v,) * 3}, lambda v: v, None),
    "obs_lag": ("센서 값이 늦게 오는 정도(ms)", [0, 1, 2, 4, 6], lambda v: {"obs_lag": v}, lambda v: 5 * v, None),
    "kp": ("위치 제어 세기(배)", [0.5, 0.7, 1.0, 1.3, 1.6], lambda v: {"servo_scale": {"kp": v}}, lambda v: v, None),
    "torque": ("토크 상한(배)", [0.6, 0.8, 1.0, 1.1], lambda v: {"servo_scale": {"torque": v}}, lambda v: v, None),
    "speed": ("무부하 속도(배)", [0.7, 0.85, 1.0, 1.1], lambda v: {"servo_scale": {"speed": v}}, lambda v: v, None),
    "play": ("다리 관절 유격(° 전체, 엔코더가 유격 앞 — 정책이 못 봄)", [0.0, 0.25, 0.5, 1.0, 2.0, 3.0], lambda v: {"play_deg": v}, lambda v: v, None),
    "play_seen": ("다리 관절 유격(° 전체, 엔코더가 유격 뒤 — 서보 출력축)", [0.0, 0.25, 0.5, 1.0, 2.0, 3.0], lambda v: {"play_deg": v, "play_seen": True}, lambda v: v, None),
}


def trained_ranges(spec: dict) -> dict:
    """그 정책이 학습에서 겪은 범위(그림 · 표에 찍는 단위로) — policy.json에서."""
    P, T = spec["plant"], spec["trained_with"]
    C = P.get("contact") or {}
    fr = C.get("foot_friction", (0.4, 1.2))
    imu = T.get("imu") or {}
    out = {"lag": [5 * x for x in P["groups"][0]["lag_steps"]], "load": list(P["friction_model"]["load_scale"]) if P.get("friction_model") else None,
           "volts": list(T["volts"]) if T.get("volts") else None, "floor": list(fr) if C.get("foot_priority") else [1.0, max(1.0, fr[1])], "enc": [0.0, round(57.2958 * float(T.get("encoder_bias_rad", 0.015)), 2)],
           "imu_pitch": [-imu["tilt_deg"], imu["tilt_deg"]] if imu else None, "imu_roll": [0.0, imu["tilt_deg"]] if imu else None,
           "gyro": [0.0, round(imu["gyro_bias"] * 57.2958, 1)] if imu else None, "obs_lag": None}
    sp = P.get("spread") or {}
    out.update({k: list(sp[k]) if sp.get(k) else None for k in ("kp", "torque", "speed")})
    return out


def _one(job):
    from sim.v2.cpu_walk import walk
    folder, kw, d, phase = job
    r = walk(folder, CMD, seconds=8.0, push=(PUSH * d[0], PUSH * d[1]), push_t=4.0 + 0.09 * phase, settle=2.0, seed=1 + phase, **kw)
    return r["fell"], r["vx"]


def sweep(folder, jobs: int = 8, only=None, base: dict | None = None) -> dict:
    """base: 훑지 않는 값을 고정한다(예: {"lag": 4, "load": 0.9}) — 없으면 그 정책이 배운 범위의 가운데. 학습 범위가 다른 정책끼리 견줄 때 같은 바탕에 놓는다."""
    base = dict(base or {})
    todo = []
    for key, (label, values, kw, show, trained) in SWEEPS.items():
        if only and key not in only:
            continue
        for v in values:
            for d in DIRS:
                for ph in range(8):
                    todo.append((key, v, (str(folder), {**base, **kw(v)}, d, ph)))
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_one, [t[2] for t in todo], chunksize=4)
    out = {}
    spec = json.loads((Path(folder) / "policy.json").read_text(encoding="utf-8"))
    TR = trained_ranges(spec)
    for (key, v, _job), (fell, vx) in zip(todo, res):
        label, _values, _kw, show, _t = SWEEPS[key]
        row = out.setdefault(key, {"label": label, "trained": TR.get(key), "rows": {}})["rows"].setdefault(str(show(v)), {"n": 0, "fell": 0, "vx": 0.0})
        row["n"] += 1
        row["fell"] += int(fell)
        row["vx"] += vx
    for k in out.values():
        for r in k["rows"].values():
            r["fell"], r["vx"] = r["fell"] / r["n"], r["vx"] / r["n"]
    return {"policy": json.loads((Path(folder) / "policy.json").read_text(encoding="utf-8"))["run"], "push": PUSH, "command": list(CMD), "sweeps": out}


def _push_one(job):
    import numpy as np

    from sim.v2.cpu_walk import walk
    folder, cmd, v, i, cond = job
    rng = np.random.default_rng(1000 + i)
    th = rng.uniform(0, 2 * np.pi)
    S = json.loads((Path(folder) / "policy.json").read_text(encoding="utf-8"))
    C = S["plant"].get("contact") or {}
    if cond.get("friction"):                                    # 조건을 정해 준 때: 그 범위의 발 – 바닥 마찰
        mu = float(rng.uniform(*cond["friction"]))
    else:                                                       # 그 정책의 학습 조건대로
        mu = float(rng.uniform(*C.get("foot_friction", (0.4, 1.2))))
        if not C.get("foot_priority"):                          # 발판에 우선순위가 없던 조건: 바닥(1.0)과 큰 쪽이 쓰였다
            mu = max(mu, 1.0)
    imu = cond["imu_deg"] if "imu_deg" in cond else float((S["trained_with"].get("imu") or {}).get("tilt_deg", 0.0))
    gb = cond["gyro_bias"] if "gyro_bias" in cond else float((S["trained_with"].get("imu") or {}).get("gyro_bias", 0.0))
    tilt = tuple(float(x) for x in rng.uniform(-imu, imu, 2))
    bias = tuple(float(x) for x in rng.uniform(-gb, gb, 3))
    hm = S["trained_with"].get("head_mass") or (0.92, 1.08)
    lags = cond.get("lag") or S["plant"]["groups"][0]["lag_steps"]      # 지연 · 마찰 배율 · 전압 · 서보 배율의 범위는 그 정책이 배운 조건에서(cond로 정해 주면 그것으로)
    F = S["plant"].get("friction_model")
    lr = cond.get("load") or (F["load_scale"] if F else None)
    vr = S["trained_with"].get("volts") or (S["plant"]["volts"], S["plant"]["volts"])
    sp = cond["spread"] if "spread" in cond else (S["plant"].get("spread") or {})
    scale = {k: float(rng.uniform(*sp[k])) for k in ("kp", "torque", "speed") if sp.get(k)}
    r = walk(folder, cmd, seconds=9.0, push=(v * np.cos(th), v * np.sin(th)), push_t=4.0 + rng.uniform(0.0, 0.7), settle=2.0, seed=i,
             lag=int(rng.integers(lags[0], lags[1] + 1)), load=float(rng.uniform(*lr)) if lr else None, volts=float(rng.uniform(*vr)), floor=mu, enc_bias_deg=float(cond.get("enc", 0.86)),
             mass_scale={"head": float(rng.uniform(*hm)), "trunk": float(rng.uniform(0.92, 1.08))}, imu_tilt_deg=tilt, gyro_bias=bias, servo_scale=scale,
             play_deg=cond.get("play"), play_seen=bool(cond.get("play_seen", False)), substeps=cond.get("substeps"))
    return r["fell"]


def pushes(folder, n: int = 256, jobs: int = 8, vs=(0.3, 0.4, 0.5, 0.6), cond: dict | None = None, first: int = 0) -> dict:
    """학습 환경의 평가(evaluate의 밀림 시험)와 같은 시험을 CPU 물리에서: 0.2 m/s로 걷는 중 · 서 있는 중에 아무 방향으로 한 번 민다(n번씩).

    벌마다 흔드는 값도 평가처럼, 그 정책이 배운 조건의 범위에서 뽑는다(명령 지연 · 서보 마찰의 배율 · 전압 · 발 – 바닥 마찰 · IMU가 기울어 달린 각 · 자이로 치우침,
    그리고 서보 영점 ±0.86° · 머리(폰)와 몸통의 질량). 무게중심 · 관절 마찰 · 회전자 관성의 흔들림은 넣지 않았다.
    cond: 정책이 달라도 같은 조건으로 견줄 때 — {"friction": (0.3, 1.2), "imu_deg": 3.0, "gyro_bias": 0.05}처럼 정해 준다.
    관절 유격은 cond의 "play"(° 전체) · "play_seen"(엔코더가 유격 뒤) · "substeps"(물리를 잘게 푸는 수) — 무작위로 뽑지 않고 모든 벌에 같은 값.
    first: 밀림 번호를 몇 번부터 쓸지(0이면 예전과 같은 밀림 — 고른 정책을 새 밀림으로 다시 잴 때 n 이상).
    """
    cond = cond or {}
    todo = [(key, v, (str(folder), cmd, v, i, cond)) for key, cmd in (("push_walk", (0.2, 0.0, 0.0)), ("push_stand", (0.0, 0.0, 0.0))) for v in vs for i in range(first, first + n)]
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_push_one, [t[2] for t in todo], chunksize=8)
    out = {"n": n, "push_walk": {}, "push_stand": {}, **({"first": first} if first else {})}
    for (key, v, _job), fell in zip(todo, res):
        out[key][str(v)] = out[key].get(str(v), 0.0) + float(fell) / n
    return out


CALM_CMDS = ((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.2, 0.0, 0.0), (0.3, 0.0, 0.0))


def _calm_one(job):
    from sim.v2.cpu_walk import walk
    folder, cmd, kw = job
    r = walk(folder, cmd, seconds=20.0, settle=4.0, detail=True, **kw)
    return {k: r[k] for k in ("fell", "seconds", "vx", "vy", "wz", "tilt_max_deg", "tau_p99")} | r["detail"]


def calm(folder, plays=(0.0, 0.5, 1.0, 2.0), jobs: int = 8, base: dict | None = None) -> dict:
    """밀지 않고 20초: 서기 · 앞 0.1 · 0.2 · 0.3 m/s를 유격마다, 엔코더가 유격 앞 · 뒤 둘 다(유격 0은 하나). 4초 뒤부터 잰 떨림 값(`cpu_walk.walk`의 detail)을 적는다 —
    유격이 떨림(제자리에서 끝없이 오가는 흔들림)을 만드는지는 유격 0과 견준다. base: 고정할 값(없으면 지연 20 ms · 마찰 0.9배)."""
    base = {"lag": 4, "load": 0.9, **(base or {})}
    todo = []
    for seen in (False, True):
        for pl in plays:
            if pl == 0 and seen:
                continue
            for cmd in CALM_CMDS:
                todo.append(("seen" if seen else "hidden", pl, cmd, (str(folder), cmd, {**base, "play_deg": pl, "play_seen": seen})))
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_calm_one, [t[3] for t in todo], chunksize=1)
    rows = [{"encoder": e, "play_deg": pl, "vx_cmd": cmd[0], **r} for (e, pl, cmd, _j), r in zip(todo, res)]
    return {"policy": json.loads((Path(folder) / "policy.json").read_text(encoding="utf-8"))["run"], "base": base, "rows": rows}


LEVERS = {"학습 조건 그대로": {}, "명령 지연만 10 ms로": {"lag": 2}, "명령 지연만 35 ms로": {"lag": 7}, "서보 마찰(부하 비례)만 없앰": {"load": 0.0},
          "서보 마찰만 1.2배로": {"load": 1.2}, "전압만 8.2 V로": {"volts": 8.2}, "전압만 6.4 V로": {"volts": 6.4},
          "셋 다 좋은 쪽(10 ms · 마찰 없음 · 8.2 V)": {"lag": 2, "load": 0.0, "volts": 8.2}, "셋 다 나쁜 쪽(35 ms · 1.2배 · 6.4 V)": {"lag": 7, "load": 1.2, "volts": 6.4},
          "폰만 가볍게(머리 0.75배)": {"mass_scale": {"head": 0.75}}, "폰만 무겁게(머리 1.05배)": {"mass_scale": {"head": 1.05}}}


def _lever_one(job):
    import numpy as np

    from sim.v2.cpu_walk import walk
    folder, name, v, i = job
    rng = np.random.default_rng(1000 + i)
    th = rng.uniform(0, 2 * np.pi)
    kw = dict(lag=int(rng.integers(2, 8)), load=float(rng.uniform(0.6, 1.2)), volts=float(rng.uniform(6.4, 8.2)), mass_scale={"head": float(rng.uniform(0.75, 1.05))})
    kw.update(LEVERS[name])
    return walk(folder, CMD, seconds=9.0, push=(v * np.cos(th), v * np.sin(th)), push_t=4.0 + rng.uniform(0.0, 0.7), seed=i, floor=1.0, enc_bias_deg=0.86, **kw)["fell"]


def levers(folder, n: int = 256, jobs: int = 8, vs=(0.4, 0.5)) -> dict:
    """무엇이 밀림 버티기를 깎는가: 학습 범위 안에서 조건 하나만 좋은 쪽 · 나쁜 쪽 끝에 고정하고 걷는 중 밀림 시험(n번씩, 나머지는 범위에서 무작위)."""
    todo = [(str(folder), name, v, i) for name in LEVERS for v in vs for i in range(n)]
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_lever_one, todo, chunksize=8)
    out = {name: {} for name in LEVERS}
    for (_f, name, v, _i), fell in zip(todo, res):
        out[name][str(v)] = out[name].get(str(v), 0.0) + float(fell) / n
    return {"n": n, "rows": out}


def table(S: dict) -> str:
    L = ["| 바꾼 것 | 값 → 넘어진 비율(걷는 속도 m/s) | 학습 때 흔든 범위 |", "| --- | --- | --- |"]
    for k in S["sweeps"].values():
        cells = " · ".join(f"{v} → {100 * r['fell']:.0f}%({r['vx']:.2f})" for v, r in k["rows"].items())
        L.append(f"| {k['label']} | {cells} | {'~'.join(str(x) for x in k['trained']) if k['trained'] else '흔들지 않음'} |")
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--only", nargs="*", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--pushes", type=int, default=0, help="평가와 같은 밀림 시험을 CPU에서 n번씩(훑기 대신)")
    ap.add_argument("--first", type=int, default=0, help="--pushes에서 밀림 번호를 몇 번부터(0이면 예전과 같은 밀림 — 다시 잴 때는 새 밀림으로 n 이상)")
    ap.add_argument("--levers", type=int, default=0, help="조건 하나씩만 좋은 쪽 · 나쁜 쪽에 고정한 밀림 시험을 n번씩")
    ap.add_argument("--friction", nargs=2, type=float, default=None, help="--pushes에서 발 – 바닥 마찰 범위를 정해 준다(없으면 그 정책의 학습 조건)")
    ap.add_argument("--imu", type=float, default=None, help="--pushes에서 IMU가 기울어 달린 각의 범위(±°)를 정해 준다")
    ap.add_argument("--gyro", type=float, default=None, help="--pushes에서 자이로 치우침의 범위(±rad/s)를 정해 준다")
    ap.add_argument("--enc", type=float, default=None, help="--pushes에서 서보 영점 오차의 범위(±°)를 정해 준다(없으면 0.86°)")
    ap.add_argument("--narrow", action="store_true", help="--pushes에서 서보 쪽을 본 학습의 조건(stage_e.yaml: 서보 배율 없음 · 마찰 0.6~1.2배 · 지연 10~35 ms)으로 — 넓게 배운 정책도 같은 조건으로 견준다")
    ap.add_argument("--base", nargs="*", default=None, metavar="이름=값", help="훑기에서 고정할 값(lag=4 load=0.9 …) — 학습 범위가 다른 정책끼리 같은 바탕에서 견줄 때")
    ap.add_argument("--play", type=float, default=None, help="--pushes에서 다리 관절 유격(° 전체 — 링크가 서보와 따로 헛도는 각). 없으면 유격 없음")
    ap.add_argument("--play-seen", action="store_true", help="--pushes · 유격에서 엔코더가 유격 뒤(서보 출력축)에서 잰다 — 없으면 유격 앞(정책이 못 봄)")
    ap.add_argument("--substeps", type=int, default=None, help="--pushes에서 5 ms 물리 한 걸음을 몇 번으로 나눠 풀지(없으면 유격을 켰을 때 10, 껐을 때 1)")
    ap.add_argument("--calm", nargs="*", type=float, default=None, metavar="유격°", help="밀지 않고 20초 걷기 · 서기를 이 유격들(° 전체)로 — 엔코더 앞 · 뒤 둘 다")
    ap.add_argument("--wide", action="store_true", help="--pushes에서 서보 쪽을 넓힌 조건(stage_w.yaml: 서보 배율 · 마찰 0.4~1.6배 · 지연 5~45 ms)으로 — 정책이 달라도 같은 조건으로 견준다")
    a = ap.parse_args()
    if a.calm is not None:
        base = {k: (int(v) if k in ("lag", "substeps") else float(v)) for k, v in (x.split("=") for x in (a.base or []))}
        R = calm(a.folder, tuple(a.calm) or (0.0, 0.5, 1.0, 2.0), a.jobs, base)
        print("| 엔코더 | 유격(°) | 명령 m/s | 넘어짐 | 속도 | 가장 크게 기운 각 | 다리 각속도 RMS | 행동 바뀜 RMS | 몸통 각속도 RMS | 헐거운 관절 최대(°) |")
        for r in R["rows"]:
            print(f"| {r['encoder']} | {r['play_deg']} | {r['vx_cmd']} | {r['fell']} | {r['vx']:.3f} | {r['tilt_max_deg']:.2f} | {r['qd_rms']:.4f} | {r['action_step_rms']:.4f} | "
                  f"{r['body_rate_rms']:.4f} | {r['play_max_deg']:.2f} |")
        if a.out:
            Path(a.out).write_text(json.dumps(R, indent=1, ensure_ascii=False), encoding="utf-8")
        return
    if a.levers:
        R = levers(a.folder, a.levers, a.jobs)
        for name, row in R["rows"].items():
            print(f"| {name} | " + " · ".join(f"{100 * x:.0f}%" for x in row.values()) + " |")
        if a.out:
            Path(a.out).write_text(json.dumps(R, indent=1, ensure_ascii=False), encoding="utf-8")
        return
    if a.pushes:
        cond = {k: v for k, v in (("friction", tuple(a.friction) if a.friction else None), ("imu_deg", a.imu), ("gyro_bias", a.gyro), ("enc", a.enc), ("play", a.play), ("substeps", a.substeps)) if v is not None}
        if a.play_seen:
            cond["play_seen"] = True
        if a.wide:
            import yaml
            W = yaml.safe_load((Path(__file__).with_name("stage_w.yaml")).read_text(encoding="utf-8"))
            cond.update({"spread": W["servo_model"]["spread"], "load": W["servo_model"]["load_scale"], "lag": W["control"]["lag_steps"]})
        if a.narrow:
            import yaml
            E = yaml.safe_load((Path(__file__).with_name("stage_e.yaml")).read_text(encoding="utf-8"))
            cond.update({"spread": {}, "load": E["servo_model"]["load_scale"], "lag": E["control"]["lag_steps"]})
        R = pushes(a.folder, a.pushes, a.jobs, cond=cond, first=a.first)
        print(json.dumps(R, ensure_ascii=False))
        if a.out:
            Path(a.out).write_text(json.dumps(R, indent=1, ensure_ascii=False), encoding="utf-8")
        return
    base = {k: (int(v) if k in ("lag", "substeps") else float(v)) for k, v in (x.split("=") for x in (a.base or []))}
    S = sweep(a.folder, a.jobs, a.only, base)
    if a.out:
        Path(a.out).write_text(json.dumps(S, indent=1, ensure_ascii=False), encoding="utf-8")
    print(table(S))


if __name__ == "__main__":
    main()
