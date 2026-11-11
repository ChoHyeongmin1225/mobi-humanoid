"""단계 3.3: 정지턱을 넣고 다시 만든 감시 모델(sim/collision/obb.yaml)이 1호기 걸음새의 명령을 막지 않는지(10.2 V 이름값, 명령마다).

    python -m sim.stage3.monitor33     # out/reports/stage33_monitor.json
"""
from __future__ import annotations

import json
from concurrent.futures import ProcessPoolExecutor

from cad import ROOT
from cad.params import load
from sim.stage3 import gate31 as g31
from sim.stage3 import gate32 as g32
from sim.stage3.gate33 import BEST

OUT = ROOT / "out" / "reports" / "stage33_monitor.json"
OPTS = ("R0", "R3", "R4", "C2")     # v0.10: R4(R3 + 발목 롤 XC430)도


def _one(args):
    o, scen, gp = args
    P = load()
    r, _ = g31.walk31(P, o, g32.base_scen(scen), gp, volts=float(P.actuation.judge_voltage), monitor_every=1, dist_every=5)
    return o, scen, {k: r.get(k) for k in ("ok", "monitor_blocked", "monitor_checked", "monitor_pairs", "min_hand_leg_mm",
                                           "max_hip_roll_out_cmd", "min_ankle_pitch_cmd")}


def main(jobs=8):
    P = load()
    if BEST not in g32.BEST_FILES:
        g32.BEST_FILES.append(BEST)
    jobs_ = []
    for o in OPTS:
        gaits, _ = g32.gaits_for(P, o)
        jobs_ += [(o, s, g["gp"]) for s, g in gaits.items() if g]
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_one, jobs_))
    out = {f"{o}__{s}": r for o, s, r in res}
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    for k, r in out.items():
        print(f"{k:22s} ok {r['ok']} 막음 {r['monitor_blocked']}/{r['monitor_checked']} {r['monitor_pairs'] or ''}")
    return out


if __name__ == "__main__":
    main()
