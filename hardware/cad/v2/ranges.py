"""v2 관절 범위: 형상이 서로 겹치지 않는 범위를 관절마다 잰다(관절 · 방향마다 프로세스 하나씩).

    python -m cad.v2.ranges           # → hardware/cad/v2/ranges.json (sim_export가 읽는다)

- 다리: 관절을 하나씩 0에서 바깥으로 돌려 처음 겹치기 직전까지(다른 관절은 0). 몸통(통)과도 본다.
- 팔 · 머리: 같은 방법. 몸통(통 · 덮개) · 왼다리(영점 자세)와도 본다.
- 두 다리 사이: 두 다리를 같이 안쪽으로 움직인 몇 가지 경우의 겹침(범위를 정하지는 않고 적어만 둔다 — 학습의 자기 충돌 벌점으로 다룬다).
형상이나 params를 바꾸면 다시 돌린다(tests/test_v2_cad.py가 지문을 본다).
"""
from __future__ import annotations

import hashlib
import json
import multiprocessing as mp
import sys
import tempfile
import time
from pathlib import Path

OUT = Path(__file__).resolve().parent / "ranges.json"
STEP = 2.5
_S = {}


def fingerprint(P, lb=None, ub=None) -> str:
    """형상의 지문: 다리 · 팔 · 머리 솔리드의 부피 · 겉 상자와 몸통 params."""
    from cad.v2 import leg, upper
    lb, ub = lb or leg.link_solids(P), ub or upper.link_solids(P)
    rows = []
    for base in (lb, ub):
        for link, lst in base.items():
            for n, s, _ in lst:
                b = s.bounding_box()
                rows.append((link, n, round(s.volume, 1), [round(v, 2) for v in (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)]))
    rows.append(("trunk", json.dumps({k: v for k, v in vars(P.trunk).items() if k != "emblem"}, sort_keys=True, default=str)))      # 가슴 장식은 관절 범위와 상관없다
    return hashlib.sha1(json.dumps(rows, sort_keys=True).encode()).hexdigest()[:16]


def _init(tmp: str):
    from build123d import import_brep
    from cad.v2 import leg, upper
    from cad.v2.params import load
    P = load()
    _S.update(P=P, tub=import_brep(str(Path(tmp) / "tub.brep")), lid=import_brep(str(Path(tmp) / "lid.brep")), lb=leg.link_solids(P), ub=upper.link_solids(P))


def _leg_task(arg):
    from cad.v2 import leg
    j, end = arg
    P, base = _S["P"], _S["lb"]
    sgn = 1.0 if end > 0 else -1.0
    a, ok, why = 0.0, 0.0, None
    while abs(a) < abs(end) - 1e-9:
        a = sgn * min(abs(a) + STEP, abs(end))
        hit = leg.overlaps(P, {j: a}, base, _S["tub"])
        if hit:
            why = [a, max(hit, key=hit.get), round(max(hit.values()), 1)]
            break
        ok = a
    return ("leg", j, sgn, ok, why)


def _arm_task(arg):
    from cad.v2 import upper
    j, end = arg
    P, base = _S["P"], _S["ub"]
    fixed = [("tub", _S["tub"]), ("lid", _S["lid"])] + [(n, s) for lst in _S["lb"].values() for n, s, _ in lst]
    sgn = 1.0 if end > 0 else -1.0
    a, ok, why = 0.0, 0.0, None
    while abs(a) < abs(end) - 1e-9:
        a = sgn * min(abs(a) + STEP, abs(end))
        hit = upper.clashes(P, {j: a}, base, fixed)
        if hit:
            why = [a, max(hit, key=hit.get), round(max(hit.values()), 1)]
            break
        ok = a
    return ("arm", j, sgn, ok, why)


def _pair_task(arg):
    from cad.v2 import leg
    name, q = arg
    hit = leg.both_legs(_S["P"], {name: q})[name]
    return ("pair", name, 0.0, len(hit), [max(hit, key=hit.get), round(max(hit.values()), 1)] if hit else None)


PAIR_CASES = {
    "둘 다 요 안쪽 10°": {"hip_yaw": -10.0}, "둘 다 요 안쪽 20°": {"hip_yaw": -20.0},
    "둘 다 롤 안쪽 5°": {"hip_roll": -5.0}, "둘 다 롤 안쪽 10°": {"hip_roll": -10.0}, "둘 다 롤 안쪽 15°": {"hip_roll": -15.0},
    "요 안쪽 20° + 롤 안쪽 10°": {"hip_yaw": -20.0, "hip_roll": -10.0},
}


def run(procs: int = 14) -> dict:
    from build123d import export_brep
    from cad.v2 import leg, torso, upper
    from cad.v2.params import load
    P = load()
    t0 = time.time()
    with tempfile.TemporaryDirectory(prefix="v2_ranges_") as tmp:
        export_brep(torso.tub(P), str(Path(tmp) / "tub.brep"))
        export_brep(torso.lid(P), str(Path(tmp) / "lid.brep"))
        tasks = [(_leg_task, (j, end)) for j in leg.JOINTS for end in leg.WANT[j] if end != 0]
        tasks += [(_arm_task, (j, end)) for j in upper.ARM_JOINTS + upper.HEAD_JOINTS for end in upper.WANT[j] if end != 0]
        tasks += [(_pair_task, (n, q)) for n, q in PAIR_CASES.items()]
        with mp.get_context("spawn").Pool(procs, initializer=_init, initargs=(tmp,)) as pool:
            res = [pool.apply_async(f, (a,)) for f, a in tasks]
            rows = [r.get() for r in res]
    out = {"fingerprint": fingerprint(P), "step_deg": STEP, "version": P.version, "leg": {}, "arm": {}, "why": {}, "both_legs": {}}
    for kind, j, sgn, ok, why in rows:
        if kind == "pair":
            out["both_legs"][j] = {"pairs": ok, "worst": why}
            continue
        lim = out[kind].setdefault(j, [0.0, 0.0])
        lim[0 if sgn < 0 else 1] = ok
        if why:
            out["why"][f"{j} {'+' if sgn > 0 else '-'}"] = why
    out["seconds"] = round(time.time() - t0)
    return out


def load_ranges() -> dict:
    return json.loads(OUT.read_text(encoding="utf-8"))


def main():
    from cad.v2 import leg, upper
    D = run()
    OUT.write_text(json.dumps(D, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"{OUT.name}: {D['seconds']}초")
    want = {**leg.WANT, **upper.WANT}
    for kind in ("leg", "arm"):
        for j, (lo, hi) in D[kind].items():
            w = want[j]
            note = "; ".join(f"{k.split()[1]}쪽 {v[0]:+.1f}°에서 {v[1]}" for k, v in D["why"].items() if k.split()[0] == j)
            print(f"  {j:15s} {lo:+7.1f} ~ {hi:+7.1f}   / 바라는 {w[0]:+d} ~ {w[1]:+d}   {note}")
    for n, r in D["both_legs"].items():
        print(f"  {n}: " + (f"{r['pairs']}쌍이 닿음(가장 큰 겹침 {r['worst'][1]} mm³ — {r['worst'][0]})" if r["pairs"] else "닿지 않음"))


if __name__ == "__main__":
    main()
