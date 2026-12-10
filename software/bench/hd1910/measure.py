"""학습 모델에 들어가는 서보 값을 잰다 — 시험마다 JSON을 남기고 '잰 값 대 가정(stage_e.yaml)' 표를 찍는다.

    python -m bench.hd1910.measure latency  --port /dev/ttyUSB0 --id 1                  # 혼만
    python -m bench.hd1910.measure speed    --port … --volts 6.4,7.4,8.2                # 혼만, 전원 공급기 전압을 바꿔 가며
    python -m bench.hd1910.measure friction --port … --mass-g 150 --arm-mm 150 --arm-mass-g 20 --arm-com-mm 75
    python -m bench.hd1910.measure hold     --port … --mass-g 800 --arm-mm 150 --arm-mass-g 20 --arm-com-mm 75
    python -m bench.hd1910.measure step     --port …                                    # 혼만, P 5 · 16
    python -m bench.hd1910.measure heat     --port … --mass-g 150 --arm-mm 150 --minutes 20
    python -m bench.hd1910.measure all --dry-run                                        # 가짜로 전부(차례: latency → speed → friction → hold → step → heat)

| 시험 | 무엇을 하나 | 달 것 | 학습 모델의 값 |
| --- | --- | --- | --- |
| latency | 목표를 쓴 뒤 위치가 움직이기 시작할 때까지(20번) | 혼만 | 명령 지연 10~35 ms(펌웨어 12 ms 더해서) |
| speed | 큰 목표로 최고 속도(전압마다) | 혼만 | ke(무부하 속도 = V/ke) |
| friction | 등속으로 천천히 · 빠르게 오가기, 추를 들기 · 내리기 | 혼 → 팔 + 가벼운 추 | 마찰 base · stribeck · load, P 16의 세기 |
| hold | 늘어진 팔을 천천히 들어 올려 더 못 드는 자리 | 팔 + 무거운 추 | 스톨(kt · V/R) · torque_limit, 전류 · 부하 눈금 |
| step | 작은 계단(8.6°) 응답, P 5 · 16 | 혼만 | P마다 위치 제어 세기, armature |
| heat | 팔을 수평으로 붙들고 온도 기록 | 팔 + 추 | 학습에는 없음(펌웨어 온도 한계 60 °C) |

팔(`--arm-*`): 혼에 나사로 묶은 곧은 막대, 추는 축에서 `--arm-mm` 떨어진 곳. 서보는 축이 수평이 되게 바이스에 받침째 묶는다(서보 몸통을 직접 물지 않는다).
모든 시험은 끝 · 오류 · Ctrl-C에서 토크를 끈다. 실물로 확인한 것은 없다.
"""
from __future__ import annotations

import math
import sys

from bench.hd1910 import analysis as an
from bench.hd1910.common import ask, assumed, base_args, latest, save, stall_at, table
from bench.hd1910.fake import RAD
from bench.hd1910.port import open_port

TESTS = ("latency", "speed", "friction", "hold", "step", "heat")


# ------------------------------------------------------------ 움직임 도구
def ramp(port, cli, sid, p_from, p_to, w, record=True, settle_s=0.0, stop=None):
    """목표를 w(rad/s)로 p_from → p_to. 기록: {'writes': [(t, 목표)], 'samples': [(t, 위치, 속도, 전류, 부하, 전압)]}."""
    sps = w / RAD
    d = 1 if p_to >= p_from else -1
    dur = abs(p_to - p_from) / sps
    writes, samples = [], []
    t0 = port.now()
    while True:
        t = port.now() - t0
        g = int(round(p_from + d * min(abs(p_to - p_from), sps * t)))
        cli.goal(sid, g)
        writes.append((port.now(), g))
        st = cli.state(sid)
        if record:
            samples.append((st["t"], st["present_position"], st["present_speed"], st["present_current"], st["present_load"], st["present_voltage"]))
        if stop and stop(samples, writes):
            break
        if t > dur + settle_s:
            break
    return {"w_cmd": w, "p_from": p_from, "p_to": p_to, "writes": writes, "samples": samples}


def move_to(port, cli, sid, target, w=2.0):
    p = cli.get(sid, "present_position")
    ramp(port, cli, sid, p, target, w, record=False)
    port.sleep(0.4)


class Lever:
    """팔 + 추: 늘어진 자리 · 수평 자리 · 위 방향을 사람에게 받아 둔다."""

    def __init__(self, port, cli, a):
        self.g0 = an.lever_torque(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm)
        self.j = an.lever_inertia(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm)
        sid = a.id
        cli.torque(sid, False)
        dry_h = 2048 + 300
        if port.dry:
            port.rig(sid=sid, lever={"g0": self.g0, "j": self.j, "q_h": dry_h, "up": 1}, enc=dry_h - 1024)
        ask(port, f"팔(추 {a.mass_g:g} g, 축에서 {a.arm_mm:g} mm)을 달고 아래로 늘어뜨린 채 손을 떼고 Enter")
        port.sleep(0.5)
        self.p_hang = cli.get(sid, "present_position")
        if port.dry:
            port.rig(sid=sid, enc=dry_h)
        ask(port, "팔을 수준기로 수평에 맞춰 손으로 받친 채 Enter")
        self.p_h = cli.get(sid, "present_position")
        if port.dry:
            port.rig(sid=sid, enc=dry_h - 1024)
        ask(port, "손을 천천히 내려 팔을 다시 늘어뜨리고 Enter")
        port.sleep(0.5)
        if abs(self.p_h - self.p_hang) < 700:
            raise SystemExit(f"늘어진 자리({self.p_hang})와 수평 자리({self.p_h})가 너무 가깝다 — 팔이 혼에 묶였는지 본다")
        self.up = 1 if self.p_h > self.p_hang else -1
        print(f"팔: 수평에서 {self.g0:.3f} N·m, 관성 {self.j * 1e3:.2f} g·m², 수평 = {self.p_h}걸음, 위 = {'+' if self.up > 0 else '−'}")

    def at(self, phi_deg) -> int:
        return int(round(self.p_h + self.up * math.radians(phi_deg) / RAD))

    def phi(self, pos) -> float:
        return math.degrees(self.up * (pos - self.p_h) * RAD)

    def info(self) -> dict:
        return {"g0": self.g0, "j": self.j, "p_hang": self.p_hang, "p_h": self.p_h, "up": self.up}


def volts_now(cli, sid) -> float:
    return cli.get(sid, "present_voltage") / 10


# ------------------------------------------------------------ 시험
def t_latency(port, cli, a) -> dict:
    sid = a.id
    ask(port, "혼만 단 채(팔 없이) 서보를 묶고 Enter")
    p0 = cli.hold_here(sid, a.p_fast)
    move_to(port, cli, sid, 2048)
    base = cli.get(sid, "present_position")
    runs = []
    for k in range(a.reps):
        d = 1 if k % 2 == 0 else -1
        start = base if d > 0 else base + a.steps
        port.sleep(0.3)
        p0 = cli.get(sid, "present_position")
        cli.goal(sid, start + d * a.steps)
        t_cmd = port.now()
        samples = []
        while port.now() - t_cmd < 0.12:
            st = cli.state(sid)
            samples.append((st["t"], st["present_position"]))
            if d * (st["present_position"] - p0) >= 60:
                break
        dts = [b[0] - a_[0] for a_, b in zip(samples, samples[1:])]
        runs.append({"t_cmd": t_cmd, "p0": p0, "dir": d, "samples": samples, "poll_ms": 1e3 * sum(dts) / len(dts) if dts else None})
    return {"p": a.p_fast, "steps": a.steps, "volts": volts_now(cli, sid), "runs": runs}


def t_speed(port, cli, a) -> dict:
    sid = a.id
    ask(port, "혼만 단 채(팔 없이 — 서보가 크게 돈다) 서보를 묶고 Enter")
    levels = []
    half = a.travel // 2
    for V in [float(x) for x in a.volts.split(",")]:
        cli.torque(sid, False)
        if port.dry:
            port.rig(supply_v=V)
        ans = ask(port, f"전원 공급기를 {V:g} V로 맞추고, 표시된 전압(V)을 넣고 Enter", key="supply_v", sid=sid)
        Vset = float(ans) if ans else V
        cli.hold_here(sid, a.p_fast)
        runs = []
        for rep in range(a.reps):
            for d in (1, -1):
                p_from, p_to = 2048 - d * half, 2048 + d * half
                move_to(port, cli, sid, p_from, w=3.0)
                cli.goal(sid, p_to)
                t0 = port.now()
                samples, vs, sp = [], [], []
                while port.now() - t0 < 1.5:
                    st = cli.state(sid)
                    samples.append((st["t"], st["present_position"]))
                    vs.append(st["present_voltage"] / 10)
                    x = (st["present_position"] - p_from) / (p_to - p_from)
                    if 0.4 <= x <= 0.85:
                        sp.append(st["present_speed"])
                    if abs(st["present_position"] - p_to) < 15:
                        break
                runs.append({"p_from": p_from, "p_to": p_to, "samples": samples, "volts_reg": sum(vs) / len(vs), "speed_reg": sp})
        w = [an.noload_speed(r) for r in runs]
        w = [x for x in w if x]
        sp = [abs(s) for r in runs for s in r["speed_reg"]]
        unit = (sum(w) / len(w)) / RAD / (sum(sp) / len(sp)) if w and sp and sum(sp) else None
        levels.append({"volts_set": Vset, "volts_reg": sum(r["volts_reg"] for r in runs) / len(runs), "runs": runs, "speed_unit": unit})
        cli.torque(sid, False)
    return {"p": a.p_fast, "travel": a.travel, "levels": levels}


def t_friction(port, cli, a) -> dict:
    sid = a.id
    ask(port, "혼만 단 채 서보를 묶고 Enter")
    cli.hold_here(sid, a.p_fric)
    half = int(round(math.radians(a.span_deg / 2) / RAD))
    lo, hi = 2048 - half, 2048 + half
    move_to(port, cli, sid, lo, w=1.0)
    unloaded = []
    for w in (a.slow, a.fast):
        for rep in range(a.reps):
            for p_from, p_to in ((lo, hi), (hi, lo)):
                port.sleep(0.3)
                unloaded.append(ramp(port, cli, sid, p_from, p_to, w))
    cli.torque(sid, False)
    out = {"p": a.p_fric, "slow": a.slow, "fast": a.fast, "span_deg": a.span_deg, "unloaded": unloaded, "volts": volts_now(cli, sid)}
    if a.mass_g:
        lev = Lever(port, cli, a)
        cli.hold_here(sid, a.p_fric)
        lo_l, hi_l = lev.at(-a.span_deg / 2), lev.at(a.span_deg / 2)
        ramp(port, cli, sid, lev.p_hang, lo_l, 0.5, record=False)
        loaded = []
        for rep in range(a.reps):
            for p_from, p_to in ((lo_l, hi_l), (hi_l, lo_l)):
                port.sleep(0.5)
                loaded.append(ramp(port, cli, sid, p_from, p_to, a.slow))
        ramp(port, cli, sid, lo_l, lev.p_hang, 0.5, record=False)
        cli.torque(sid, False)
        out.update(lever=lev.info(), loaded=loaded)
    return out


def t_hold(port, cli, a) -> dict:
    sid = a.id
    lev = Lever(port, cli, a)
    runs = []
    for rep in range(a.reps):
        cli.hold_here(sid, a.p_fast)
        top = lev.at(80)
        p_start = cli.get(sid, "present_position")

        def stalled(samples, writes):
            if len(samples) < 10:
                return False
            t_last = samples[-1][0]
            old = [s for s in samples if s[0] <= t_last - 0.4]
            if not old:
                return False
            moved = abs(samples[-1][1] - old[-1][1])
            err = lev.up * (writes[-1][1] - samples[-1][1]) * RAD
            return moved <= 3 and err > math.radians(20)

        def strains(samples, writes):                           # 서보가 힘을 쓰기 시작했다(오차 2°) — 여기부터 천천히
            return bool(samples) and lev.up * (writes[-1][1] - samples[-1][1]) * RAD > math.radians(2)

        r0 = ramp(port, cli, sid, p_start, top, a.lift_w, stop=strains)
        r = ramp(port, cli, sid, r0["writes"][-1][1], top, a.creep_w, stop=stalled)   # 천천히 다가가야 팔이 관성으로 넘어 올라가 멈추지 않는다
        g = r["writes"][-1][1]
        t_hold0 = port.now()
        tail = []
        while port.now() - t_hold0 < a.stall_s:                 # 목표를 그 자리에 둔 채 버틴다(짧게 — 열)
            cli.goal(sid, g)
            st = cli.state(sid)
            tail.append(st)
        last = [s for s in tail if s["t"] >= tail[-1]["t"] - 0.5] or tail
        pos = sorted(s["present_position"] for s in last)[len(last) // 2]
        phi = lev.phi(pos)
        too_light = phi > -3.0 or lev.up * (pos - top) > -40
        med = lambda k: sorted(s[k] for s in last)[len(last) // 2]
        runs.append({"phi_deg": phi, "tau_lift": None if too_light else lev.g0 * math.cos(math.radians(phi)), "too_light": too_light,
                     "volts": med("present_voltage") / 10, "current": med("present_current"), "load": med("present_load"),
                     "temp": med("present_temperature"), "samples": r["samples"][-200:]})
        here = cli.get(sid, "present_position")
        ramp(port, cli, sid, here, lev.p_hang, 0.6, record=False)
        cli.torque(sid, False)
        port.sleep(a.rest_s)
    if any(r["too_light"] for r in runs):
        print(f"추가 가볍다 — 팔이 수평 위까지 올라갔다(수평 토크 {lev.g0:.2f} N·m). 더 무겁게: 학습 모델 스톨 {stall_at(assumed(), 7.4):.2f} N·m · "
              "판매처 사양 1.47 N·m(15 kgf·cm)보다 크게")
    return {"p": a.p_fast, "lever": lev.info(), "runs": runs}


def t_step(port, cli, a) -> dict:
    sid = a.id
    ask(port, "혼만 단 채(팔 없이) 서보를 묶고 Enter")
    size = int(round(math.radians(a.size_deg) / RAD))
    traces = []
    for P in [int(x) for x in a.ps.split(",")]:
        cli.hold_here(sid, P)
        move_to(port, cli, sid, 2048 - size // 2, w=1.0)
        goal = 2048 - size // 2
        port.sleep(0.5)
        for rep in range(a.reps):
            for d in (1, -1):
                port.sleep(0.4)
                p_start = cli.get(sid, "present_position")
                new = goal + d * size
                cli.goal(sid, new)
                t_cmd = port.now()
                samples = []
                while port.now() - t_cmd < a.window_s:
                    st = cli.state(sid)
                    samples.append((st["t"], st["present_position"]))
                traces.append({"p": P, "volts": volts_now(cli, sid), "t_cmd": t_cmd, "p_start": p_start, "goal_old": goal, "goal_new": new, "samples": samples})
                goal = new
        cli.torque(sid, False)
    return {"size_deg": a.size_deg, "traces": traces}


def t_heat(port, cli, a) -> dict:
    sid = a.id
    lev = Lever(port, cli, a)
    amb = ask(port, "실내 온도(°C, 온도계)를 넣고 Enter", key="ambient")
    ambient = float(amb) if amb else (port.truth.ambient_c if port.dry else float("nan"))
    cli.hold_here(sid, a.p_fast)
    target = lev.at(a.phi_deg)
    ramp(port, cli, sid, lev.p_hang, target, 0.5, record=False)
    samples = []
    t0 = port.now()
    try:
        while port.now() - t0 < a.minutes * 60:
            st = cli.state(sid)
            samples.append({"t": st["t"] - t0, "temp": st["present_temperature"], "current": st["present_current"], "load": st["present_load"],
                            "volts": st["present_voltage"] / 10, "pos": st["present_position"]})
            if st["present_temperature"] >= a.max_c:
                print(f"{a.max_c:g} °C에 닿아 멈춘다")
                break
            if len(samples) % 30 == 0:
                print(f"  {samples[-1]['t'] / 60:5.1f}분  {st['present_temperature']} °C")
            port.sleep(a.period)
    finally:
        here = cli.get(sid, "present_position")
        ramp(port, cli, sid, here, lev.p_hang, 0.6, record=False)
        cli.torque(sid, False)
    tau = lev.g0 * math.cos(math.radians(a.phi_deg))
    return {"p": a.p_fast, "lever": lev.info(), "phi_deg": a.phi_deg, "torque_nm": tau, "ambient_c": ambient, "limit_c": a.max_c,
            "current_ma": 6.5, "R": assumed()["R"], "samples": samples}


RUN = {"latency": t_latency, "speed": t_speed, "friction": t_friction, "hold": t_hold, "step": t_step, "heat": t_heat}


# ------------------------------------------------------------ 표
def report(test: str, data: dict) -> list:
    """그 시험 하나의 '잰 값 대 가정' 표 → 행 목록(찍기도 한다)."""
    R = {t: latest(t) for t in TESTS}
    R[test] = data
    X = an.analyse(R)
    A = X["A"]
    rows = []
    if test == "latency":
        l = X["latency"]
        tot = None if l["lag_ms"] is None else l["lag_ms"] + an.FW_READ_TO_WRITE_MS
        rows = [["서보 안 지연(포물선 맞춤, ms)", "—", l["lag_ms"]],
                ["처음 2걸음 움직인 때(ms)", "—", l["first_change_ms"]],
                ["읽기 한 번(ms)", "—", l["poll_ms"]],
                [f"합: 서보 + 펌웨어 읽기→쓰기 {an.FW_READ_TO_WRITE_MS:.0f} ms", f"{A['lag_ms'][0]}~{A['lag_ms'][1]}(학습)", tot]]
    elif test == "speed":
        for p in X.get("speed", {}).get("points", []):
            rows.append([f"무부하 속도 @{p['volts']:.2f} V(rad/s)", an.model_noload(A, p["volts"]), p["w"]])
            if p.get("speed_reg_unit"):
                rows.append([f"  현재 속도 1눈금(걸음/s) @{p['volts']:.2f} V", 50, p["speed_reg_unit"]])
            rows.append([f"  전압 읽기 − 공급기(V) @{p['volts_set']:g} V", 0.0, p["volts"] - p["volts_set"]])
        rows.append(["ke(V·s/rad)", A["ke"], X.get("speed", {}).get("ke")])
        rows.append(["ke — 전압 사이 기울기로", A["ke"], X.get("speed", {}).get("ke_slope")])
    elif test == "friction":
        f = X.get("friction", {})
        frA = an.friction_from_A(A)
        rows = [[f"마찰 @{data['slow']} rad/s(N·m)", an.b_at(frA, data["slow"]), f.get("b_slow")],
                [f"마찰 @{data['fast']} rad/s(N·m)", an.b_at(frA, data["fast"]), f.get("b_fast")],
                [f"부하 비례 계수 @{data['slow']} rad/s", an.c_at(frA, data["slow"]), f.get("c_slow")],
                [f"위치 제어 세기 P {data['p']}(정적, N·m/rad)", A["kp"].get(data["p"], 0) * data["volts"] / A["volts"], f.get("kp")],
                ["맞춤 잔차(N·m)", "—", f.get("rms_nm")]]
    elif test == "hold":
        h = X.get("hold", {})
        V = h.get("volts", A["volts"])
        rows = [["들다가 멈춘 팔 각(수평 기준 °)", "—", h.get("phi_deg")],
                [f"들 수 있는 토크 @{V:.2f} V(N·m)", an.model_lift(A, V), h.get("tau_lift")],
                [f"스톨 토크 @{V:.2f} V(N·m)", stall_at(A, V), h.get("stall_V")],
                ["밀려 내려가지 않는 토크(계산, N·m)", stall_at(A, V) * (1 + an.c_at(an.friction_from_A(A), 0)) + an.b_at(an.friction_from_A(A), 0), h.get("hold_back")],
                ["kt/R(N·m/V)", A["kt"] / A["R"], h.get("kt_R")],
                ["스톨 때 현재 전류(눈금)", stall_at(A, V) / A["kt"] / 0.0065, h.get("current_reg")],
                ["스톨 때 현재 부하(눈금)", "1000?", h.get("load_reg")]]
        if h.get("current_reg") and h.get("stall_V"):
            kt = h["kt_R"] * A["R"]
            rows.append(["  → 전류 1눈금(mA, kt를 믿으면)", 6.5, h["stall_V"] / kt * 1e3 / h["current_reg"]])
    elif test == "step":
        s = X.get("step", {})
        V = s.get("volts", A["volts"])
        for P in sorted(s.get("kp", {})):
            m = an.model_step_metrics(A, P, data["traces"], X["L"])
            rows += [[f"P {P}: 위치 제어 세기 @{V:.2f} V(N·m/rad)", m["kp"], s["kp"][P]],
                     [f"P {P}: 63%에 닿는 시간(ms)", m["t63_ms"], s["t63_ms"][P]],
                     [f"P {P}: 넘침(%)", m["overshoot_pct"], s["overshoot_pct"][P]]]
        rows += [["관성 armature(kg·m²)", A["armature"], s.get("J")], ["맞춤 잔차(°)", "—", s.get("rms_deg")]]
    elif test == "heat":
        h = X.get("heat", {})
        rows = [["걸린 토크(N·m)", "—", data["torque_nm"]], ["정상 온도(°C)", "—", h.get("T_inf")], ["시간 상수(s)", "—", h.get("tau_s")],
                ["열저항(K/W, 전류 6.5 mA 눈금 · R 4.91 Ω 가정)", "—", h.get("R_th")], [f"{data['limit_c']:g} °C까지(s)", "—", h.get("t_to_limit_s")],
                ["학습 모델", "온도 없음 — 펌웨어 60 °C에서 걷기 멈춤", None]]
    print(table(rows, ["값", "가정(stage_e.yaml)", "잰 값"]))
    return rows


# ------------------------------------------------------------ 인자
def add_lever(ap, mass=0.0):
    ap.add_argument("--mass-g", type=float, default=mass, help="추 질량(g, 저울)")
    ap.add_argument("--arm-mm", type=float, default=150.0, help="축에서 추까지(mm)")
    ap.add_argument("--arm-mass-g", type=float, default=20.0, help="팔 자체 질량(g)")
    ap.add_argument("--arm-com-mm", type=float, default=75.0, help="축에서 팔 자체 무게중심까지(mm)")


def args_for(test, argv):
    """하위 명령마다의 인자(기본값이 다르다)."""
    ap = base_args(f"measure {test}")
    ap.add_argument("--p-fast", type=int, default=32, help="빠른 시험 · 버티기의 P(서보 안 값)")
    ap.add_argument("--p-fric", type=int, default=16, help="마찰 시험의 P")
    ap.add_argument("--reps", type=int, default=None)
    ap.add_argument("--steps", type=int, default=200, help="latency: 계단 크기(걸음)")
    ap.add_argument("--volts", default="6.4,7.4,8.2", help="speed: 전원 공급기 전압들(V)")
    ap.add_argument("--travel", type=int, default=3000, help="speed: 움직일 거리(걸음, 3000 = 264°)")
    ap.add_argument("--slow", type=float, default=0.15, help="friction: 느린 속도(rad/s)")
    ap.add_argument("--fast", type=float, default=2.0, help="friction: 빠른 속도(rad/s)")
    ap.add_argument("--span-deg", type=float, default=80.0, help="friction: 오갈 범위(°)")
    ap.add_argument("--lift-w", type=float, default=0.25, help="hold: 서보가 힘을 쓰기 전까지 목표를 올리는 속도(rad/s)")
    ap.add_argument("--creep-w", type=float, default=0.06, help="hold: 그 뒤 더 못 들 때까지의 속도(rad/s)")
    ap.add_argument("--stall-s", type=float, default=1.0, help="hold: 멈춘 뒤 버티는 시간(s, 짧게 — 열)")
    ap.add_argument("--rest-s", type=float, default=10.0, help="hold: 되풀이 사이 쉼(s)")
    ap.add_argument("--ps", default="5,16", help="step: P들")
    ap.add_argument("--size-deg", type=float, default=8.6, help="step: 계단 크기(°)")
    ap.add_argument("--window-s", type=float, default=0.35, help="step: 기록 시간(s)")
    ap.add_argument("--minutes", type=float, default=20.0, help="heat: 최대 시간(분)")
    ap.add_argument("--max-c", type=float, default=60.0, help="heat: 이 온도에서 멈춤")
    ap.add_argument("--period", type=float, default=2.0, help="heat: 기록 간격(s)")
    ap.add_argument("--phi-deg", type=float, default=0.0, help="heat: 팔 각(수평 0)")
    ap.add_argument("--hold-mass-g", type=float, default=800.0, help="all: hold의 추(g)")
    add_lever(ap, {"friction": 150.0, "hold": 800.0, "heat": 150.0}.get(test, 150.0))
    a = ap.parse_args(argv)
    if a.reps is None:
        a.reps = {"latency": 20, "speed": 1, "friction": 1, "hold": 3, "step": 2}.get(test, 1)
    if test == "friction" and a.mass_g <= 0:
        a.mass_g = 0.0
    return a


def run_one(test, a):
    port, cli = open_port(a)
    if not cli.ping(a.id):
        raise SystemExit(f"ID {a.id} 답 없음 — python -m bench.hd1910.scan")
    try:
        data = RUN[test](port, cli, a)
    finally:
        try:
            cli.torque(a.id, False)
        except Exception:
            pass
    data["dry_truth_used"] = vars(port.truth) if port.dry else None
    save(test, a, data)
    rows = report(test, data)
    port.close()
    return data, rows


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in TESTS + ("all",):
        print(__doc__)
        raise SystemExit(2)
    test, rest = argv[0], argv[1:]
    if test == "all":
        out = {}
        for t in TESTS:
            a = args_for(t, rest)
            if t == "hold":
                a.mass_g = a.hold_mass_g
            print(f"\n=== {t} ===")
            out[t] = run_one(t, a)[0]
        return out
    return run_one(test, args_for(test, rest))[0]


if __name__ == "__main__":
    main()
