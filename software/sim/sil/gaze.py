"""시선(SPEC 11장 4-3: 'GAZE 상한, 화면 속 눈 먼저')을 펌웨어로 돌려 확인한다 — 단계 3.6의 고개 동작(params stage3.head36.motions)을 GAZE 명령으로 보낸다.

    python -m sim.sil.gaze                 # → out/reports/stage43_gaze.json(약 1분)

- 고개 동작 다섯(좌우 보기·끄덕임(계단)·고개 젖히기·숙임 끝 ↔ 들기 끝·사람 따라 보기 30 Hz): 목 서보가 실제로 낸 최고 속도, 목 토크 게이트(계단 동작은 짧은 동작,
  따라 보기는 10초 RMS), 폰 앞 방향 하중 × 3 < 10 N(SPEC 5장), 감시 막음.
- 겹침: 시선이 끝에서 끝으로 가는 동안 끄덕임(150%) · 인사(150%)를 같이 — 목의 속도가 시선 상한에 몸짓의 것이 더해진다(같은 축이면 180 + 141 °/s). 그때의 폰 하중과 목 토크.
- 걸으며: 걷기 0.20 m/s + 따라 보기 + 끄덕임 — 넘어지지 않는가, 폰 하중.
- 늦음: GAZE 프레임이 보드에 닿은 때부터 목 엔코더가 움직이기 시작할 때까지(보드 쪽 몫 — SPEC의 150 ms는 카메라부터).
'화면 속 눈 먼저'는 폰 앱이 하는 일이라 트윈의 폰 앱 흉내(sim.twin.app)에서 본다(tests/test_twin.py).
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp

import numpy as np

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage43_gaze.json"


def profile_step(x: float, u: float, g: float, vmax: float, a: float, dt: float) -> tuple:
    """시선의 사다리꼴 속도 — 펌웨어 Gaze::step의 파이썬 기준(한 축, 단위는 무엇이든 같게). → (새 자리, 새 속도).
    주기마다 '남은 거리 안에서 멈출 수 있는 가장 큰 속도'까지만 올린다: 남은 거리 d에서 이번 주기에 0.5(v + vn)dt를 가고 vn²/(2a)로 멈추려면
    vn ≤ −a·dt/2 + sqrt((a·dt/2)² + 2a(d − 0.5·v·dt)). 속도·가속은 늘 한도 안이고, 멈춘 뒤 다시 움직이지 않는다."""
    e = g - x
    s = 1.0 if e >= 0 else -1.0
    d = abs(e)
    v = u * s
    adt, h = a * dt, 0.5 * a * dt
    if 0.0 <= v <= adt * 1.0001 and d <= 0.5 * v * dt + 1e-9:
        return g, 0.0
    arg = h * h + 2.0 * a * (d - 0.5 * v * dt)
    cap = math.sqrt(arg) - h if arg > 0 else 0.0
    vn = min(v + adt, vmax, cap)
    if vn < v - adt:
        vn = v - adt
    return x + s * 0.5 * (v + vn) * dt, s * vn


class NeckWatch:
    """물리 걸음마다 목 두 관절의 각속도(°/s)·각가속도 최대(실제 움직임, 10 ms 창으로 고른 값)."""

    def __init__(self, s):
        sim = s.sim
        self.i = [sim.joints.index(j) for j in ("neck_pan", "neck_tilt")]
        self.v = [sim.vadr[i] for i in self.i]
        self.on = False
        self.vmax = np.zeros(2)
        self.buf = []
        prev = s.plant.on_step

        def on_step(sim_):
            if prev is not None:
                prev(sim_)
            if not self.on:
                return
            self.buf.append(np.degrees(sim_.d.qvel[self.v]))
            if len(self.buf) >= 10:
                self.vmax = np.maximum(self.vmax, np.abs(np.mean(self.buf, axis=0)))
                self.buf.clear()
        s.plant.on_step = on_step


def _stand(case=None):
    from sim.sil import gestures as G
    from sim.sil.harness import Sil
    P = load()
    ws, imu = G.gate_sim(P, case)
    s = Sil(sim=ws, imu=imu)
    nw = NeckWatch(s)
    w = G.Watch(s, P)
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(3.0 + float(P.stage3.com_x_est.pre_s))
    return P, s, ws, w, nw


def _finish(P, s, ws, w, nw, ta, tb, td, kind, x0, extra=None):
    from sim.sil import gestures as G
    from sim.stage3.servo import window_rms
    x = s.state()
    gate = G.short_gate(ws, (ta, tb), (tb, td), float(P.stage3.motions32.short_window_s))
    neck = {}
    t, tau, _q = ws.torques()
    k = (t >= tb) & (t < td)
    for j in ("neck_pan", "neck_tilt"):
        i = ws.joints.index(j)
        r = dict(gate["joints"][j])
        if kind == "continuous":                               # 계속하는 동작: 10초 창 RMS
            r["rms10"] = round(window_rms(tau[k, i], float(ws.dt), float(P.stage3.gate.rms_window_s)), 3)
            r["rms_ratio"] = round(r["rms10"] / float(ws.sp[i]["rms_lim"]), 3)
        neck[j] = r
    ph = w.probe.summary()
    out = {"ok": bool(x["act"] in ("HOLD", "WALK", "STOPPING") and not ws.fallen() and not w.reflex and not w.fallen), "act": x["act"], "fell": bool(ws.fallen()), "reflex": bool(w.reflex),
           "mon_blocked": int(x["mon_blocked"] - x0["mon_blocked"]), "neck_v_dps": [round(float(v), 1) for v in nw.vmax], "neck": neck,
           "neck_worst": round(max(max(r["peak_ratio"], r["rms_ratio"]) for r in neck.values()), 3), "phone_n": ph["worst_n"], "phone_x3": round(3.0 * ph["worst_n"], 2),
           "phone_parts": {k_: v["n"] for k_, v in ph.items() if isinstance(v, dict)}, "tilt_max_deg": round(w.tilt, 1), "events": [e for e in s.phone.event_names() if e != "GESTURE_DONE"],
           "gestures": [g[2] for g in s.phone.gesture_results()]}
    out.update(extra or {})
    return out


def motion(name: str) -> dict:
    """고개 동작 하나를 GAZE로(계단 동작은 그 시각에 한 번, 따라 보기는 30 Hz로 계속)."""
    from sim.stage3 import head36 as h36
    P, s, ws, w, nw = _stand()
    mo = P.stage3.head36.motions[name]
    s.plant.record = True
    ta = float(ws.d.time)
    s.run(3.0)
    tb = float(ws.d.time)
    x0 = s.state()
    w.on = nw.on = True
    t0 = s.bus.t
    last = {"g": None, "t": -1.0}

    def cyc(s_):
        w.cycle(s_)
        t = s_.bus.t - t0
        g = h36.head_target(mo, t)
        key = (round(g["neck_pan"], 2), round(g["neck_tilt"], 2))
        if key != last["g"] and t - last["t"] >= 1.0 / 30.0 - 1e-9:      # 30 Hz 이하로
            s_.phone.gaze(*key)
            last["g"], last["t"] = key, t
    s.run(float(mo.seconds), on_cycle=cyc)
    s.phone.gaze(0.0, 0.0)
    s.run(1.5, on_cycle=w.cycle)
    td = float(ws.d.time)
    return {"name": name, "kind": str(mo.kind), **_finish(P, s, ws, w, nw, ta, tb, td, str(mo.kind), x0)}


def overlap(gesture: str, speed: int = 150, sweep=(-90.0, 90.0), tilt=(0.0, 0.0)) -> dict:
    """시선이 끝에서 끝으로 가는 동안(상한 속도) 몸짓을 같이 — 목 속도가 겹친다."""
    from sim.sil import gestures as G
    P, s, ws, w, nw = _stand()
    s.phone.gaze(sweep[0], tilt[0])
    s.run(2.0)
    s.plant.record = True
    ta = float(ws.d.time)
    s.run(3.0)
    tb = float(ws.d.time)
    x0 = s.state()
    w.on = nw.on = True
    s.phone.gaze(sweep[1], tilt[1])
    s.phone.gesture(gesture, 0, speed)
    T = sum(G.spec()["moves"][gesture]["t"]) * G.scale_of(speed)
    s.run(max(T, 1.4) + 1.0, on_cycle=w.cycle)
    td = float(ws.d.time)
    return {"name": f"{gesture}+sweep", "kind": "short", **_finish(P, s, ws, w, nw, ta, tb, td, "short", x0)}


def walking(vx: float = 0.20) -> dict:
    """걸으며 따라 보기(params head36.walk_track) + 끄덕임 두 번."""
    from sim.sil.harness import Sil
    from sim.stage3 import head36 as h36
    P = load()
    s = Sil()                                                  # 걷기는 걷기 평가의 모델(판정 모델·식별 서보 값)로
    ws = s.sim
    nw = NeckWatch(s)
    from sim.sil import gestures as G
    w = G.Watch(s, P)
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(5.0)
    s.plant.record = True
    ta = float(ws.d.time)
    s.run(2.0)
    tb = float(ws.d.time)
    x0 = s.state()
    s.phone.set_mode("WALK")
    s.phone.walk(vx)
    s.run(2.0)
    w.on = nw.on = True
    fn = h36.walk_track_fn(P)
    t0 = s.bus.t
    st = {"next": 0.0, "nods": 0}

    def cyc(s_):
        w.cycle(s_)
        t = s_.bus.t - t0
        if t >= st["next"]:
            st["next"] = t + 1.0 / 30.0
            g = fn(t)
            s_.phone.gaze(g["neck_pan"], g["neck_tilt"])
        if st["nods"] < 2 and t >= 3.0 + 3.0 * st["nods"]:
            st["nods"] += 1
            s_.phone.gesture("nod", 0, 150)
    s.run(10.0, on_cycle=cyc)
    p_end = ws.d.qpos[0:2].copy()
    td = float(ws.d.time)
    s.phone.walk(0.0)
    s.phone.stop(0)
    s.run(4.0, on_cycle=w.cycle)
    out = _finish(P, s, ws, w, nw, ta, tb, td, "continuous", x0, {"end_act": s.state()["act"]})
    return {"name": "walk+track+nod", "kind": "continuous", **out}


def latency(n: int = 12) -> dict:
    """GAZE 프레임이 보드의 UART에 닿은 때부터 (가) 펌웨어가 목 목표를 바꿀 때까지 (나) 목 엔코더가 0.3° 움직일 때까지(ms). 주기 안의 여러 때에 보내 본다."""
    P, s, ws, _w, _nw = _stand()
    ip = s.core.joints.index("neck_pan")
    isim = ws.joints.index("neck_pan")
    rows = []
    for k in range(n):
        s.phone.gaze(0.0, 0.0)
        s.run(1.2)
        s.run(0.0037 * k)                                      # 주기 안의 다른 때에
        q0 = float(ws.joint_angles()[isim])
        tg0 = float(s.state()["target"][ip])
        t_send = s.bus.t
        s.phone.gaze(30.0, 0.0)
        seen = {"tg": None, "mv": None}

        def step(sim_):
            if seen["mv"] is None and abs(float(sim_.joint_angles()[isim]) - q0) > math.radians(0.3):
                seen["mv"] = s.bus.t
        prev = s.plant.on_step
        s.plant.on_step = step

        def cyc(s_):
            if seen["tg"] is None and abs(float(s_.state()["target"][ip]) - tg0) > 1e-4:
                seen["tg"] = s_.bus.t
        s.run(0.3, on_cycle=cyc)
        s.plant.on_step = prev
        rows.append(((seen["tg"] or math.nan) - t_send, (seen["mv"] or math.nan) - t_send))
    a = np.array(rows) * 1000.0
    return {"name": "latency", "n": n, "to_target_ms": {"min": round(float(np.nanmin(a[:, 0])), 1), "max": round(float(np.nanmax(a[:, 0])), 1), "mean": round(float(np.nanmean(a[:, 0])), 1)},
            "to_motion_ms": {"min": round(float(np.nanmin(a[:, 1])), 1), "max": round(float(np.nanmax(a[:, 1])), 1), "mean": round(float(np.nanmean(a[:, 1])), 1)}}


def _job(args):
    kind, a = args
    try:
        return {"motion": motion, "overlap": lambda g: overlap(g), "overlap_tilt": lambda g: dict(overlap(g, sweep=(0.0, 0.0), tilt=(-50.0, 20.0)), name=f"{g}+tilt sweep"),
                "walking": lambda _x: walking(), "latency": lambda _x: latency()}[kind](a)
    except Exception as e:
        return {"name": f"{kind}:{a}", "ok": False, "error": repr(e)[:300]}


def run(jobs=8, log=print) -> dict:
    P = load()
    todo = [("motion", n) for n in P.stage3.head36.motions] + [("overlap", "nod"), ("overlap", "bow"), ("overlap_tilt", "nod"), ("walking", None), ("latency", None)]
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(_job, todo, chunksize=1)
    lim = float(P.head.pull_off_min_n)
    out = {"limit": {"v_dps": float(P.neck.gaze.v_max_dps), "a_dps2": float(P.neck.gaze.a_max_dps2), "phone_n": lim}, "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, default=float), encoding="utf-8")
    for r in rows:
        if r.get("name") == "latency":
            log(f"늦음: 목표 바뀜 {r['to_target_ms']} ms · 엔코더가 움직임 {r['to_motion_ms']} ms")
        elif "error" in r:
            log(r)
        else:
            log(f"{r['name']:18s} {'통과' if r['ok'] and r['neck_worst'] < 1.0 and r['phone_x3'] < lim and r['mon_blocked'] == 0 else '미달'} 목 속도 {r['neck_v_dps']} °/s · 목 토크 비 {r['neck_worst']} · 폰 × 3 {r['phone_x3']} N · 감시 {r['mon_blocked']} · 기울기 {r['tilt_max_deg']}° {r['events']}")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=8)
    run(ap.parse_args().jobs)
