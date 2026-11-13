"""단계 3.7 정지턱 다시 보기(SPEC v1.12 8장 공통).

    python -m sim.scripts.stops37 gaps       # 정지턱 자세의 서보 틈: 같은 팔·다리 이웃 관절의 범위 전체와 정지턱 자리까지 0.5° 간격
                                             #   → out/reports/stage37_stop_gaps.json(약 2분, 일꾼 spawn) — 참고 표(SPEC v1.13 8장 공통)
    python -m sim.scripts.stops37 zones [--step 1]   # 판정 ①(SPEC v1.13): 다리 정지턱마다 이웃 관절 격자, 범위 끝 → 정지턱을 0.25° 간격으로
                                             #   돌리며 '실제로 들어가는' 자세만(출력물끼리 처음 닿으면 그 각에서 멈춤) 서보 틈 1.0 mm 미만이 새로
                                             #   생기는지 → out/reports/stage37_stop_zones.json(1° 격자 약 3분)

3.4 점검(sim/scripts/stops34.py)은 정지턱 자세에서 다른 관절을 0°(무릎은 고관절 −45°, 고관절 −25° 이하 한 줄)로만 두었다.
여기서는 관절마다 바로 위·아래 관절(params stop_check 아님 — 아래 NEIGHBORS)을 범위 끝 ± 정지턱 여유(stage2_checks.stop_margin)까지
0.5° 격자로 두고, 그 정지턱 각에서 서보(몸체·혼)와 관절 건너편 부품 사이 가장 가까운 거리를 잰다. 쌍 고르기는 stops34.servo_gaps와 같다
(같은 사슬·몸통, 어깨 피치는 몸통 막이, 관절과 함께 바뀌는 쌍만 — 그 관절 0°에서와 0.05 mm 넘게 다른 쌍).
거리는 단계 2 MJCF 부품 기본 형상(정지턱 포함)의 mj_geomDistance(겹치면 음수). 경계 구로 먼저 거른다.
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load
from sim.scripts import stops34 as S
from sim.scripts import sweep2

OUT = ROOT / "out" / "reports" / "stage37_stop_gaps.json"
OUT_ZONES = ROOT / "out" / "reports" / "stage37_stop_zones.json"
LEG_CASES = ("l_hip_yaw", "l_hip_roll", "l_hip_pitch", "l_knee", "l_ankle_pitch", "l_ankle_roll")
SWEEP = 0.25                                  # 판정 ①: 범위 끝 → 정지턱 돌리는 간격(°)
STEP = 0.5
CAP = 6.0                                     # mm — 이보다 먼 쌍은 보지 않는다
NEIGHBORS = {                                 # 같은 팔·다리에서 바로 위·아래 관절(왼쪽·목. 오른쪽은 거울)
    "neck_pan": ("neck_tilt",),
    "neck_tilt": ("neck_pan",),
    "l_shoulder_pitch": ("l_shoulder_roll",),
    "l_shoulder_roll": ("l_shoulder_pitch", "l_elbow"),
    "l_elbow": ("l_shoulder_roll",),
    "l_hip_yaw": ("l_hip_roll",),
    "l_hip_roll": ("l_hip_yaw", "l_hip_pitch"),
    "l_hip_pitch": ("l_hip_roll", "l_knee"),
    "l_knee": ("l_hip_pitch", "l_ankle_pitch"),
    "l_ankle_pitch": ("l_knee", "l_ankle_roll"),
    "l_ankle_roll": ("l_ankle_pitch",),
}


def grid(P, joint):
    """이웃 관절 값: 범위 끝 ± 정지턱 여유까지 STEP 간격(끝 포함)."""
    lo, hi = P.joint_ranges[joint]
    mg = float(P.stage2_checks.stop_margin)
    return np.round(np.arange(float(lo) - mg, float(hi) + mg + 1e-9, STEP), 6)


def pairs_for(M, joint):
    """stops34.servo_gaps와 같은 쌍: 서보·혼 geom ↔ 관절 건너편 geom(같은 몸체 아님), 분류 same·torso(+ 어깨 피치는 몸통만)."""
    m = M.m
    jid = m.joint(joint).id
    mov = M.subtree(m.jnt_bodyid[jid])
    cls = S.classes_for(joint)
    servo = [g for g in M.geoms if M.kind(g) in ("servo", "horn")]
    out = []
    for s in servo:
        for g in M.geoms:
            if g == s or m.geom_bodyid[g] == m.geom_bodyid[s]:
                continue
            if (m.geom_bodyid[s] in mov) == (m.geom_bodyid[g] in mov):
                continue
            c = sweep2.classify((M.body(s), M.body(g)))
            if c not in cls:
                continue
            if "arm" in cls and "base_link" not in (M.body(s), M.body(g)) and c == "arm":
                continue
            out.append((s, g))
    return sorted(set(out))


def _set(m, d, adr, q):
    d.qpos[:] = m.qpos0
    for a, v in zip(adr, q):
        d.qpos[a] = math.radians(v)
    mujoco.mj_kinematics(m, d)


def scan_case(M, joint, sign, stop, log=None):
    """정지턱 각 stop에서 이웃 관절 격자 전체: 가장 가까운 서보 틈과 그 자세·쌍, 이웃 관절 값마다 가장 가까운 값(그림·표용)."""
    m, d = M.m, M.d
    P = M.P
    nb = NEIGHBORS[joint]
    axes = [grid(P, k) for k in nb]
    adr = [m.jnt_qposadr[m.joint(k).id] for k in (joint, *nb)]
    pairs = pairs_for(M, joint)
    A = np.array([a for a, _ in pairs], int)
    B = np.array([b for _, b in pairs], int)
    rb = (m.geom_rbound[A] + m.geom_rbound[B]) * 1000.0
    ft = np.zeros(6)
    best = (math.inf, None, None)
    per = [dict() for _ in nb]                         # 이웃 관절 값 → 그 값에서 가장 가까운 틈
    n = 0
    mesh = np.meshgrid(*axes, indexing="ij")
    flat = [x.ravel() for x in mesh]
    ref_cache = {}
    for idx in range(len(flat[0])):
        qn = [float(f[idx]) for f in flat]
        _set(m, d, adr, [stop, *qn])
        n += 1
        cen = np.linalg.norm(d.geom_xpos[A] - d.geom_xpos[B], axis=1) * 1000.0 - rb
        cand = np.nonzero(cen < CAP)[0]
        if not len(cand):
            continue
        vals = []
        for i in cand:
            v = mujoco.mj_geomDistance(m, d, int(A[i]), int(B[i]), CAP / 1000.0, ft) * 1000.0
            if v < CAP:
                vals.append((v, int(i)))
        if not vals:
            continue
        vals.sort()
        got = None
        for v, i in vals:                              # 관절과 함께 바뀌는 쌍만(그 관절 0°와 비교)
            key = (i, *qn)
            if key not in ref_cache:
                _set(m, d, adr, [0.0, *qn])
                ref_cache[key] = mujoco.mj_geomDistance(m, d, int(A[i]), int(B[i]), 0.08, ft) * 1000.0
                _set(m, d, adr, [stop, *qn])
            if abs(ref_cache[key] - v) > 0.05:
                got = (v, i)
                break
        if got is None:
            continue
        v, i = got
        for k, x in enumerate(qn):
            per[k][x] = min(per[k].get(x, math.inf), v)
        if v < best[0]:
            best = (v, dict(zip(nb, qn)), (M.name(int(A[i])), M.name(int(B[i]))))
    out = {"joint": joint, "dir": "+" if sign > 0 else "-", "stop": stop, "neighbors": list(nb),
           "grid": [[float(a[0]), float(a[-1]), STEP] for a in axes], "poses": n, "pairs": len(pairs),
           "min_mm": None if not math.isfinite(best[0]) else round(best[0], 2), "at": best[1], "pair": best[2],
           "by_neighbor": [{f"{x:g}": round(v, 2) for x, v in sorted(p.items())} for p in per]}
    if log:
        log(f"{joint:16s} {out['dir']} 정지 {stop:7.2f}°: 이웃 {nb} {n}자세 — 가장 가까움 {out['min_mm']} mm {best[2]} @ {best[1]}")
    return out


def _case_job(args):
    joint, sign, stop = args
    M = S.Model(load())
    return scan_case(M, joint, sign, stop)


def stop_angles(P):
    """관절·방향마다 정지턱 각(stops34.first_hit — 단계 2 MJCF에서 처음 닿는 각, 어깨 피치는 롤 −5°)."""
    M = S.Model(P)
    out = []
    for c in S.cases(M):
        j, sign, end, base = c["joint"], c["sign"], c["end"], dict(c["base"])
        if "shoulder_pitch" in j:
            base[f"{j[0]}_shoulder_roll"] = float(P.stop_check.shoulder_rolls[0])
        hit, _ = S.first_hit(M, j, sign, end, base)
        out.append((j, sign, float(end + sign * float(P.stage2_checks.stop_margin)) if hit is None else float(hit)))
    return out


def gaps(jobs=12, log=print):
    P = load()
    t0 = time.time()
    todo = stop_angles(P)
    log(f"[{time.time() - t0:4.0f}s] 정지턱 {len(todo)}곳 — 이웃 관절 격자 훑기")
    with ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn")) as ex:
        rows = list(ex.map(_case_job, todo))
    gmin = float(P.stop_check.servo_gap_min)
    for r in rows:
        r["pass"] = bool(r["min_mm"] is None or r["min_mm"] >= gmin)
        log(f"{r['joint']:16s} {r['dir']} 정지 {r['stop']:7.2f}°: {r['poses']:6d}자세 가장 가까움 {r['min_mm']} mm {r['pair']} @ {r['at']}"
            f" {'✓' if r['pass'] else '✗'}")
    out = {"step_deg": STEP, "cap_mm": CAP, "servo_gap_min": gmin, "rows": rows, "pass": all(r["pass"] for r in rows),
           "seconds": round(time.time() - t0, 1)}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"[{time.time() - t0:4.0f}s] 끝 → {OUT}")
    return out


# ------------------------------------------------------------------ 판정 ①(SPEC v1.13 8장 공통)
def _zone_job(args):
    """한 정지턱의 이웃 관절 격자 일부(part_idx/nparts): 범위 끝에서 출력물끼리 이미 닿음(blocked_in_range), 범위 끝 서보 틈 < 1(already),
    범위 끝 → 정지턱 사이 서보 틈 < 1이 출력물끼리 닿기 전에 생김(new = ① 실패), 출력물끼리 정지턱보다 먼저 닿아 멈춤(stopped_by_print_early).
    쌍은 '그 관절 0°와 0.05 mm 넘게 다른 쌍'만(서보 쌍은 pairs_for, 출력물 쌍은 서보·혼이 아닌 형상끼리 같은 사슬·몸통)."""
    joint, sign, stop, step, part_idx, nparts = args
    P = load()
    M = S.Model(P)
    m, d = M.m, M.d
    nb = NEIGHBORS[joint]
    mg = float(P.stage2_checks.stop_margin)
    axes = [np.round(np.arange(float(P.joint_ranges[k][0]) - mg, float(P.joint_ranges[k][1]) + mg + 1e-9, step), 6) for k in nb]
    adr = [m.jnt_qposadr[m.joint(k).id] for k in (joint, *nb)]
    mov = M.subtree(m.jnt_bodyid[m.joint(joint).id])
    cls = S.classes_for(joint)
    servo_pairs = pairs_for(M, joint)
    sv = {g for g in M.geoms if M.kind(g) in ("servo", "horn")}
    pr = [g for g in M.geoms if g not in sv]
    print_pairs = [(a, b) for a in pr for b in pr if a < b and m.geom_bodyid[a] != m.geom_bodyid[b]
                   and (m.geom_bodyid[a] in mov) != (m.geom_bodyid[b] in mov) and sweep2.classify((M.body(a), M.body(b))) in cls]
    SA, SB = (np.array([x[k] for x in servo_pairs], int) for k in (0, 1))
    PA, PB = (np.array([x[k] for x in print_pairs], int) for k in (0, 1))
    srb = (m.geom_rbound[SA] + m.geom_rbound[SB]) * 1000.0
    prb = (m.geom_rbound[PA] + m.geom_rbound[PB]) * 1000.0
    ft = np.zeros(6)
    end = float(P.joint_ranges[joint][1 if sign > 0 else 0])
    n_sw = int(round(abs(stop - end) / SWEEP))
    angles = [end + sign * SWEEP * i for i in range(n_sw + 1)]
    if abs(angles[-1] - stop) > 1e-6:
        angles.append(stop)

    def dist(a, b, cap):
        return mujoco.mj_geomDistance(m, d, int(a), int(b), cap / 1000.0, ft) * 1000.0

    def near(A, B, rb, cap):
        return np.nonzero(np.linalg.norm(d.geom_xpos[A] - d.geom_xpos[B], axis=1) * 1000.0 - rb < cap)[0]

    flat = np.array(np.meshgrid(*axes, indexing="ij")).reshape(len(nb), -1).T[part_idx::nparts]
    cnt = {"poses": 0, "blocked_in_range": 0, "already": 0, "new": 0, "stopped_by_print_early": 0}
    new = []
    for qn in flat:
        qn = [float(x) for x in qn]
        cnt["poses"] += 1
        ref = {}

        def changed(kind, i, a, b, v, ang):
            if (kind, i) not in ref:
                _set(m, d, adr, [0.0, *qn])
                ref[(kind, i)] = dist(a, b, 80.0)
                _set(m, d, adr, [ang, *qn])
            return abs(ref[(kind, i)] - v) > 0.05

        status, hit = "ok", None
        for k_ang, ang in enumerate(angles):
            _set(m, d, adr, [ang, *qn])
            pmin = min([v for i in near(PA, PB, prb, 0.6) for v in [dist(PA[i], PB[i], 0.6)]
                        if v < 0.6 and changed("p", int(i), PA[i], PB[i], v, ang)] or [math.inf])
            smin, sp = math.inf, None
            for i in near(SA, SB, srb, 3.0):
                v = dist(SA[i], SB[i], 3.0)
                if v < min(3.0, smin) and changed("s", int(i), SA[i], SB[i], v, ang):
                    smin, sp = v, (M.name(int(SA[i])), M.name(int(SB[i])))
            if k_ang == 0:
                if pmin <= 0.0:
                    status = "blocked_in_range"
                    break
                if smin < 1.0:
                    status = "already"
                    break
                continue
            if smin < 1.0:
                status, hit = "new", (round(smin, 2), round(ang, 2), sp)
                break
            if pmin <= 0.0:
                status = "stopped_by_print_early" if abs(ang - stop) > 0.3 else "ok"
                break
        if status in cnt:
            cnt[status] += 1
        if status == "new":
            new.append({"neighbors": dict(zip(nb, qn)), "gap_mm": hit[0], "at_deg": hit[1], "pair": hit[2]})
    return joint, sign, stop, cnt, new


def zones(step=1.0, jobs=12, log=print):
    """판정 ①: 다리 정지턱(왼쪽 — 오른쪽은 거울) 전부. 새로 생긴 서보 틈 < 1.0 mm가 모두 0이면 통과."""
    P = load()
    t0 = time.time()
    cases = [c for c in stop_angles(P) if c[0] in LEG_CASES]
    nparts = 4
    todo = [(j, s, st, step, k, nparts) for j, s, st in cases for k in range(nparts)]
    with ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn")) as ex:
        res = list(ex.map(_zone_job, todo))
    rows = {}
    for j, s, st, cnt, new in res:
        key = f"{j}{'+' if s > 0 else '-'}"
        r = rows.setdefault(key, {"joint": j, "dir": "+" if s > 0 else "-", "stop": st, "counts": {}, "new": []})
        for k, v in cnt.items():
            r["counts"][k] = r["counts"].get(k, 0) + v
        r["new"] += new
    for r in rows.values():
        r["new"].sort(key=lambda x: x["gap_mm"])
        log(f"{r['joint']:16s} {r['dir']} 정지 {r['stop']:7.2f}°: {r['counts']}")
    out = {"grid_deg": step, "sweep_deg": SWEEP, "rows": list(rows.values()),
           "pass": all(r["counts"]["new"] == 0 for r in rows.values()), "seconds": round(time.time() - t0, 1)}
    OUT_ZONES.parent.mkdir(parents=True, exist_ok=True)
    OUT_ZONES.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"[{time.time() - t0:4.0f}s] 판정 ① 새로 생긴 서보 틈 < 1 mm 0: {out['pass']} → {OUT_ZONES}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("gaps", "zones"))
    ap.add_argument("--jobs", type=int, default=12)
    ap.add_argument("--step", type=float, default=1.0, help="zones: 이웃 관절 격자 간격(°)")
    a = ap.parse_args()
    if a.what == "gaps":
        gaps(a.jobs)
    elif a.what == "zones":
        zones(a.step, a.jobs)


if __name__ == "__main__":
    main()
