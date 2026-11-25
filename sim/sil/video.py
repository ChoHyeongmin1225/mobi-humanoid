"""단계 4-1 영상 — 펌웨어(SIL)가 움직인 시뮬과, 정책을 다시 배우기 전·뒤를 찍는다(그리기는 sim.walk.video.render 그대로).

    python -m sim.sil.video                 # 모두(장면마다 따로 프로세스, --jobs 4)
    python -m sim.sil.video fw_walk fw_fall_front
    python -m sim.sil.video --list

결과: out/walk_report/vid/S41_<장면>.mp4 · .jpg · .json(두 보행 페이지가 여기서 가져간다). 아래 띠 둘째 줄에는 펌웨어 상태가 바뀌는 때를 적는다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from cad import ROOT
from sim.walk import video as wv

OUT = wv.OUT
RL = ROOT / "out" / "rl"
BASE_RUN = "B5_plate_R3_s2"            # 다시 배우기 전(11-20의 기본 조건, 같은 씨앗)
NEW_RUN = "B5_plate_R3_s2_real2"       # 펌웨어에 올린 정책

ACT_KO = {"IDLE": "대기(토크 끔)", "MOVE": "정해진 자세로 가는 중", "HOLD": "자세를 지키며 버팀", "WALK": "걷기 — 배운 정책", "STOPPING": "멈춤 걸음",
          "FROZEN": "자세 고정", "FALLEN": "넘어짐 판정 — 몸 관절의 힘을 낮춤", "SHUTDOWN": "끄기 동작(뒤로 눕기)", "DEBUG": "관절 시험"}


class Rec:
    """SimPlant.tap(물리 걸음마다 qpos)과 Sil.cycle_tap(펌웨어 상태가 바뀌는 때)을 받아 적는다."""

    def __init__(self):
        self.rows, self.notes, self.last, self.t_abs, self.on = [], [], {}, 0.0, True
        self.next = 0.0

    def step(self, sim):
        self.t_abs = float(sim.d.time)
        if self.on and self.t_abs + 1e-9 >= self.next:
            self.rows.append((self.t_abs, sim.d.qpos.copy()))
            self.next += 1.0 / wv.FPS

    def note(self, text: str):
        self.notes.append((self.t_abs, text))

    def cycle(self, s):
        x = s.state()
        cur = {"act": x["act"], "reflex": x["reflex"], "relax": x["neck_relaxed"], "slow": x["tilted_slow"], "torque": x["torque_on"] != 0}
        old = self.last
        if old:
            if cur["reflex"] and not old["reflex"]:
                self.note("목 반사 — 화면을 바닥에서 돌린다")
            if cur["act"] != old["act"]:
                self.note(ACT_KO.get(cur["act"], cur["act"]))
            if cur["relax"] and not old["relax"]:
                self.note("몸이 멎었다 — 목의 목표를 지금 각도로(힘 빼기)")
            if cur["slow"] != old["slow"]:
                self.note("느리게 기울었다 — 넘어짐으로 보지 않는다(반사 없음, 걷기 멈춤)" if cur["slow"] else "바로 섰다 — 풀림")
            if old["torque"] and not cur["torque"]:
                self.note("토크 끔")
        self.last = cur

    def cut(self, t0: float, t1: float | None = None, speed: int = 1):
        """t0~t1만 남기고 시각을 0부터로. speed배속이면 프레임을 건너뛴다(시각 글자는 실제 시각 그대로)."""
        rows = [(t - t0, q) for t, q in self.rows if t >= t0 - 1e-9 and (t1 is None or t <= t1)]
        before = [x for t, x in self.notes if t < t0]
        notes = ([(0.0, before[-1])] if before else []) + [(t - t0, x) for t, x in self.notes if t >= t0 and (t1 is None or t <= t1)]
        return rows[::speed], notes


def _tilt_deg(q) -> float:
    w, x, y, z = q[3:7]
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def _hook(rec):
    from sim.sil.harness import Sil, SimPlant
    SimPlant.tap = rec.step
    Sil.cycle_tap = rec.cycle


# ---------------------------------------------------------------- 장면: 펌웨어(SIL)
def fw_walk(rec):
    """서기 → 걷기 0.30 m/s → 멈춤 걸음 → 서기로 넘김."""
    from sim.sil.harness import Sil
    s = Sil()
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(5.0)
    t0 = rec.t_abs
    s.run(1.0)
    s.phone.set_mode("WALK")
    s.phone.walk(0.30)
    rec.note("폰: 걷기 0.30 m/s")
    s.run(6.0)
    s.phone.walk(0.0)
    s.phone.stop(0)
    rec.note("폰: 멈춤 — 두 걸음 더 디뎌 발을 모은다")
    s.run(4.0)
    x = s.state()
    rows, notes = rec.cut(t0)
    return rows, notes, {"title": "펌웨어가 걷게 한 것(SIL)", "sub": "서기 → 걷기 0.30 m/s → 멈춤 걸음 → 서기", "caption": "서기 → 걷기 0.30 m/s → 멈춤 → 서기", "ok": x["act"] == "HOLD" and not s.sim.fallen()}


def fw_turn(rec):
    """걸으며 180° 돌기(0.15 m/s, 1.2 rad/s)."""
    from sim.sil.harness import Sil
    s = Sil()
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(5.0)
    t0 = rec.t_abs
    s.run(0.6)
    s.phone.set_mode("WALK")
    s.phone.walk(0.15, 0.0, 1.2)
    rec.note("폰: 걷기 0.15 m/s + 돌기 1.2 rad/s")
    yaw0 = _yaw(s.sim.d.qpos)
    turned = {"t": None}

    def cyc(s_):
        if turned["t"] is None and abs(_wrap(_yaw(s_.sim.d.qpos) - yaw0)) >= math.radians(178.0):
            turned["t"] = rec.t_abs
            rec.note("180° 돌았다")
    s.run(6.0, on_cycle=cyc, until=lambda s_: turned["t"] is not None and rec.t_abs - turned["t"] > 0.3)
    s.phone.walk(0.0)
    s.phone.stop(0)
    rec.note("폰: 멈춤")
    s.run(3.5)
    rows, notes = rec.cut(t0)
    return rows, notes, {"title": "펌웨어가 걷게 한 것(SIL)", "sub": "걸으며 180° 방향 전환", "caption": "걸으며 180° 돌기", "ok": not s.sim.fallen()}


def _yaw(q) -> float:
    w, x, y, z = q[3:7]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _fall(rec, direction: str, pick: int):
    from cad.params import load
    from sim.sil import falls
    P = load()
    case = [c for _n, c in falls.cases(P, quick=True) if c["dir"] == direction][pick]
    r = falls.fall_run_sil(P, case)
    t_fall = next((t for t, q in rec.rows if _tilt_deg(q) > 6.0), rec.rows[-1][0] - 4.0)
    rows, notes = rec.cut(t_fall - 1.2)
    notes = [(0.0, f"서 있다(고개 팬 {case['pan']:+.0f}° · 틸트 {case['tilt']:+.0f}°) — 곧 밀린다")] + [n for n in notes if n[0] > 0.0]
    ko = {"front": "앞으로", "back": "뒤로", "side": "옆으로"}[direction]
    return rows, notes, {"title": "넘어짐 반사(펌웨어가 판단)", "sub": f"{ko} 넘어짐 — 밀기 {case['impulse_ns']:.1f} N·s", "caption": f"{ko} 넘어짐: 목 반사 → 넘어짐 판정 → 목 힘 빼기",
                         "ok": bool(r["fell"]) and not r["screen_first_spec"] and not r["screen_any_spec"], "screen_first": bool(r["screen_first_spec"]), "fw": r["fw"],
                         "poster_dt": 1.2 + 0.9}


def fw_fall_front(rec):
    return _fall(rec, "front", 1)


def fw_fall_back(rec):
    return _fall(rec, "back", 0)


def fw_lift(rec):
    """서 있는 로봇을 손으로 들어 60°/s로 앞으로 숙였다가 되돌려 내려놓는다 — 반사가 켜지지 않아야 한다."""
    from sim.sil import falls
    r = falls.lift_run_sil("pitch+", 60.0, "STAND")
    z0 = rec.rows[int(len(rec.rows) * 0.3)][1][2]
    t_up = next((t for t, q in rec.rows if t > 3.0 and q[2] > z0 + 0.004), 5.0)
    rows, notes = rec.cut(t_up - 0.8)
    notes = [(0.0, "서 있다 — 손으로 몸통을 잡아 든다")] + [n for n in notes if n[0] > 0.0]
    return rows, notes, {"title": "들어 올려 기울이기(펌웨어가 판단)", "sub": "손으로 들어 60°/s로 90° 숙였다가 내려놓음", "caption": "들어 올려 천천히 기울임: 반사 없음",
                         "poster_dt": 0.8 + 1.0 + 1.3, "ok": not r.get("reflex", True), "result": {k: v for k, v in r.items() if isinstance(v, (bool, int, float, str))}}


def fw_shutdown(rec):
    """끄기 명령 → 앉기 → 뒤로 눕기 → 다리 펴기 → 토크 끔(2배속)."""
    from sim.sil import falls
    r = falls.shutdown_run_sil("lie")
    t_off = next((t for t, x in rec.notes if x == ACT_KO["MOVE"] and t > 4.0), 5.3)
    rows, notes = rec.cut(t_off - 0.8, speed=2)
    notes = [(0.0, "서 있다 — 끄기 명령")] + [n for n in notes if n[0] > 0.0]
    return rows, notes, {"title": "끄기 동작(펌웨어)", "sub": f"앉기 → 뒤로 눕기 → 다리 펴기 → 토크 끔(2배속) · 바닥 충격 꼭대기 {r['peak_n']:.0f} N", "caption": f"끄기 동작(2배속): 바닥 충격 {r['peak_n']:.0f} N",
                         "ok": not r["reflex"] and not r["fallen_event"], "result": {k: v for k, v in r.items() if isinstance(v, (bool, int, float, str))}, "speed_x": 2}


def fw_collapse(rec):
    """견줄 것: 앉은 자세에서 토크만 끈다(3.6의 끄기 자세 무너짐)."""
    from sim.sil import falls
    r = falls.shutdown_run_sil("collapse")
    t_end = rec.rows[-1][0]
    rows, notes = rec.cut(t_end - 3.0 - 1.0)
    notes = [(0.0, "앉은 자세"), (1.0, "토크 끔 — 무너진다")]
    return rows, notes, {"title": "견줄 것: 앉은 자세에서 토크만 끔", "sub": f"끄기 동작 없이 무너짐 · 바닥 충격 꼭대기 {r['peak_n']:.0f} N", "caption": f"토크만 끔: 바닥 충격 {r['peak_n']:.0f} N",
                         "ok": True, "result": {k: v for k, v in r.items() if isinstance(v, (bool, int, float, str))}}


# ---------------------------------------------------------------- 장면: 정책을 다시 배우기 전·뒤(파이썬 평가)
def _policy(run: str, seconds: float, cmd_fn, est: dict | None):
    from sim.walk import w2
    from sim.walk.policy import Runner
    if est is not None:
        os.environ["WALK_ESTIMATOR"] = json.dumps(est)
    else:
        os.environ.pop("WALK_ESTIMATOR", None)
    r = Runner(RL / run, xml_path=w2.judge_xml(json.loads((RL / run / "policy.json").read_text(encoding="utf-8"))["foot"]))
    fr = {}

    def on_start(sim, _r):
        fr["f"] = wv.Frames(sim, chain=sim.on_step)
        sim.on_step = fr["f"]
    ok, _lg = r.run(0.0, 0.0, 0.0, seconds=seconds, on_start=on_start, every=1000, cmd_fn=cmd_fn, stop_when_fallen=False)
    return fr["f"].rows, ok, r


def _bias(run: str, which: str):
    bias = 10.0
    rows, ok, r = _policy(run, 8.0, lambda t: (0.20 * min(t / 1.0, 1.0), 0.0, 0.0), {"capture": "truth", "cap_bias_mm": [bias, 0.0]})
    dist = float(np.hypot(*(rows[-1][1][:2] - rows[0][1][:2])))
    notes = [(0.0, f"명령 0.20 m/s · 정책이 보는 포획점을 앞으로 {bias:.0f} mm 틀어 줌")] + ([(float(r.fell_at), "넘어짐")] if not ok else [])
    return rows, notes, {"title": f"포획점 추정이 {bias:.0f} mm 치우칠 때 — {which}", "sub": "명령 0.20 m/s(파이썬 평가)", "caption": f"{which}: 8초에 {dist:.2f} m" + ("" if ok else " — 넘어짐"),
                         "ok": True, "fell": not ok, "dist_m": round(dist, 3)}


def pol_bias_before(rec):
    return _bias(BASE_RUN, "다시 배우기 전")


def pol_bias_after(rec):
    return _bias(NEW_RUN, "다시 배운 뒤")


def _stop(run: str, which: str):
    rows, ok, r = _policy(run, 8.0, lambda t: ((0.30 * min(t / 1.0, 1.0), 0.0, 0.0) if t < 4.5 else (0.0, 0.0, 0.0)), None)
    notes = [(0.0, "명령 0.30 m/s"), (4.5, "멈춤 명령")] + ([(float(r.fell_at), "넘어짐")] if not ok else [])
    return rows, notes, {"title": f"멈추라고 했을 때 — {which}", "sub": "0.30 m/s로 걷다가 멈춤 명령(파이썬 평가)", "caption": f"{which}: 멈춘 뒤 두 발의 자리", "ok": True, "fell": not ok,
                         "poster_dt": 7.5}


def pol_stop_before(rec):
    return _stop(BASE_RUN, "다시 배우기 전")


def pol_stop_after(rec):
    return _stop(NEW_RUN, "다시 배운 뒤")


SCENES = {f.__name__: f for f in (fw_walk, fw_turn, fw_fall_front, fw_fall_back, fw_lift, fw_shutdown, fw_collapse, pol_bias_before, pol_bias_after, pol_stop_before, pol_stop_after)}
ORDER = list(SCENES)


def make(name: str) -> dict:
    rec = Rec()
    _hook(rec)
    rows, notes, meta = SCENES[name](rec)
    path = OUT / f"S41_{name}.mp4"
    res = wv.render(rows, path, meta["title"], meta["sub"], "plate", None, notes=notes, poster_at=meta.get("poster_dt"))
    res.update(meta, name=f"S41_{name}", stage="4-1", scene=name, cond="S41", foot="plate", vx=0.0, wz=0.0, order=ORDER.index(name), notes=[[round(t, 2), x] for t, x in notes])
    path.with_suffix(".json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description="단계 4-1 영상")
    ap.add_argument("names", nargs="*")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args(argv)
    if a.list:
        print("\n".join(f"{k}: {(f.__doc__ or '').strip()}" for k, f in SCENES.items()))
        return 0
    names = a.names or ORDER
    if len(names) == 1:
        r = make(names[0])
        print(f"{r['name']}: {r['seconds']} s, {r['bytes'] / 1e6:.2f} MB, ok={r.get('ok')}", flush=True)
        return 0
    procs, rc = [], 0                                           # 장면마다 따로 프로세스(그리기 창·펌웨어 라이브러리가 프로세스마다 하나)
    todo = list(names)
    while todo or procs:
        while todo and len(procs) < a.jobs:
            n = todo.pop(0)
            procs.append((n, subprocess.Popen([sys.executable, "-m", "sim.sil.video", n])))
        n, p = procs.pop(0)
        if p.wait() != 0:
            print(f"{n}: 실패", flush=True)
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main())
