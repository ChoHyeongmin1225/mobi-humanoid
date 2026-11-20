"""넘어짐 머리 반사 시험 묶음을 펌웨어 코드로 다시 돌린다(SPEC 11장 4-1 완료 기준) — sim/stage3/head36.py fall_run과 같은 모델·같은 밀기·같은 관찰
(FloorWatch)이고, 판단(기울기 → 목 반사·넘어짐 판정)과 서보 명령만 펌웨어(firmware/core)가 한다: IMU 원시값 → 기울기 필터 → 45°에서 목 반사,
50°에서 몸 관절 Goal PWM 100.

    python -m sim.sil.falls                # 네 묶음(앞·뒤·옆 40 + 다른 씨앗 160 + 고개 정면 48 + 정면 근처 숙인 고개 96) → out/reports/stage41_falls.json
    python -m sim.sil.falls --quick        # 첫 묶음 40번만
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage41_falls.json"


def fall_run_sil(P, case, after_s=None, lift=None):
    """한 번 넘어뜨리기(펌웨어가 판단). case = head36.fall_cases의 한 줄. → 결과 사전(head36.fall_run의 것 + 펌웨어 쪽 시각)."""
    from sim.sil.harness import Sil
    from sim.stage3 import gate31 as g31
    from sim.stage3 import head36 as h36
    from sim.stage3 import scenarios as sc
    from sim.walk.servo import WalkSim
    f, sf = P.stage3.head36.fall, P.safety.fall
    det = float(sf.detect_deg)
    opt = g31.resolve(P, h36.OPTION)
    sim = WalkSim(opt["variant"], P, None, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], xml_path=h36.fall_xml(P), servo_set="spec")
    sim.set_pose(sc.stand_pose(P))
    s = Sil(sim=sim)
    m, d = sim.m, sim.d
    watch = h36.FloorWatch(sim, P)
    b = m.body("base_link").id
    st = {"F": None, "t_end": 0.0, "t_det": None, "dir": None, "at_det": None, "fw_reflex": None, "fw_fallen": None, "fw_dir": None, "neck_at_reflex": None}

    def on_step(sim_):
        d.xfrc_applied[b, :3] = st["F"] if (st["F"] is not None and d.time < st["t_end"]) else 0.0
        watch(sim_)
        if st["t_det"] is None:
            ang, dname = h36._tilt_dir(sim_)
            if ang > det:                                        # 참값 기준의 판정 순간(관찰의 시작 — head36과 같게)
                st.update(t_det=float(d.time), dir=dname, at_det=watch._neck(d))
                watch.t0 = float(d.time)
    s.plant.on_step = on_step

    def on_cycle(s_):
        if st["fw_reflex"] is None or st["fw_fallen"] is None:
            x = s_.state()
            if st["fw_reflex"] is None and x["reflex"]:
                st.update(fw_reflex=float(d.time), fw_dir=x["fall_dir"], neck_at_reflex=watch._neck(d), fw_goal=np.degrees(x["target"][:2]).round(1).tolist())
            if st["fw_fallen"] is None and x["act"] == "FALLEN":
                st["fw_fallen"] = float(d.time)

    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(4.0, on_cycle=on_cycle)
    s.phone.gaze(case["pan"], case["tilt"])                       # 고개를 돌리고 선다
    s.run(float(f.settle_s) + 1.0, on_cycle=on_cycle)
    stood = s.state()["act"] == "HOLD" and st["t_det"] is None
    a = math.radians(case["angle_deg"])
    R0 = d.xmat[b].reshape(3, 3)
    st["F"] = R0 @ np.array([math.cos(a), math.sin(a), 0.0]) * case["impulse_ns"] / float(f.push_s)
    st["t_end"] = float(d.time) + float(f.push_s)
    t_push = float(d.time)
    s.run(3.0 + float(f.after_s if after_s is None else after_s), on_cycle=on_cycle,
          until=lambda s_: st["t_det"] is not None and d.time - st["t_det"] >= float(f.after_s if after_s is None else after_s))
    hits = watch.phone_hits
    Rph = d.geom_xmat[watch.phone].reshape(3, 3)
    x = s.state()
    return {"case": case, "stood": bool(stood), "fell": st["t_det"] is not None, "detect_dir": st["dir"], "phone_hits": hits[:4], "phone_first": hits[0][1] if hits else None,
            "screen_first": bool(hits and hits[0][1] == "screen"), "screen_first_spec": bool(watch.spec_hits and watch.spec_hits[0][1]),
            "screen_any_spec": any(h for _, h, _ in watch.spec_hits), "screen_down_end": round(float(-Rph[2, 0]), 3),
            "first_bodies": sorted(watch.first_body.items(), key=lambda kv: kv[1])[:4], "at_first_contact": watch.at_first, "at_phone_contact": watch.at_phone,
            "neck_at_detect": st["at_det"], "neck_at_reflex": st["neck_at_reflex"], "reflex_goal": st.get("fw_goal"),
            "after_phone": ({k: round(v, 3) for k, v in watch.win.items()} | {"window_s": watch.win_s}) if watch.at_phone else None,
            "phone_pre_impact_n": round(float(watch.pre_impact), 3),
            # 펌웨어 쪽: 반사·판정 시각(참값 판정 순간 기준 s — 음수면 먼저), 방향, 사건
            "fw": {"reflex_dt": None if st["fw_reflex"] is None or st["t_det"] is None else round(st["fw_reflex"] - st["t_det"], 3),
                   "fallen_dt": None if st["fw_fallen"] is None or st["t_det"] is None else round(st["fw_fallen"] - st["t_det"], 3),
                   "reflex_after_push": None if st["fw_reflex"] is None else round(st["fw_reflex"] - t_push, 3),
                   "dir": st["fw_dir"], "act": x["act"], "events": s.phone.event_names(), "torque_on": x["torque_on"],
                   "body_pwm": float(np.max(s.plant.pwm[2:])), "neck_pwm": float(np.min(s.plant.pwm[:2]))}}


def _job(args):
    name, case = args
    P = load()
    r = fall_run_sil(P, case)
    r["set"] = name
    return r


def cases(P, quick=False) -> list:
    """3.6 다시 확인의 네 묶음: 기본 40, 다른 씨앗 160, 고개 정면 48, 정면 근처 숙인 고개 96."""
    from sim.stage3 import head36 as h36
    from sim.stage3 import recheck36 as r36
    out = [("base", c) for c in h36.fall_cases(P)]
    if quick:
        return out
    rc = P.stage3.head36.recheck
    out += [("extra", c) for c in h36.fall_cases(P, n=int(rc.extra_n), seed=int(rc.extra_seed))]      # 다른 씨앗으로 방향마다 extra_n번(recheck36 reflex_verify와 같은 것)
    out += [("zero", c) for c in r36.center_cases(P, zero=True)]
    out += [("center", c) for c in r36.center_cases(P)]
    return out


def table(rows) -> dict:
    by = {}
    for r in rows:
        b = by.setdefault(r["set"], {"n": 0, "fell": 0, "screen_first": 0, "screen_first_spec": 0, "reflex": 0, "fallen": 0, "dir_same": 0, "late": 0})
        b["n"] += 1
        b["fell"] += r["fell"]
        b["screen_first"] += r["screen_first"]
        b["screen_first_spec"] += r["screen_first_spec"]
        b["reflex"] += r["fw"]["reflex_dt"] is not None
        b["fallen"] += r["fw"]["fallen_dt"] is not None
        b["dir_same"] += r["fell"] and r["fw"]["dir"] == r["detect_dir"]
        b["late"] += r["fell"] and (r["fw"]["reflex_dt"] is None or r["fw"]["reflex_dt"] > 0.0)      # 목 반사가 참값 50° 순간보다 늦었다(45°에서 먼저여야 한다)
    tot = {k: sum(v[k] for v in by.values()) for k in next(iter(by.values()))}
    return {"by_set": by, "total": tot}


def run(quick=False, jobs=6, log=print) -> dict:
    P = load()
    todo = cases(P, quick)
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=20) as pool:
        rows = pool.map(_job, todo, chunksize=1)
    T = table(rows)
    out = {"n": len(rows), "table": T, "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, default=float), encoding="utf-8")
    for k, v in T["by_set"].items():
        log(f"{k:8s} {v}")
    log(f"모두     {T['total']}")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    run(a.quick, a.jobs)
