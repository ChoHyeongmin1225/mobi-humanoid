"""사람 보행 공개 자료(Fukuchi, Fukuchi & Duarte 2018, PeerJ 6:e4640, figshare 10.6084/m9.figshare.5722711, CC BY 4.0)를 로봇과 같은
기록 틀(sim.walk.metrics.GaitLog)로 바꿔 같은 지표 계산기로 잰다(보행 연구 W0 — '사람다움은 같은 프루드 수에서 무차원 값으로 잰다').

    python -m sim.walk.human fetch            # vendor/fukuchi2018/에 받고(약 690 MB, md5 확인) 트레드밀·정지 파일만 푼다(저장소에는 넣지 않는다)
    python -m sim.walk.human run [--jobs N]   # 51명 × 트레드밀 8속도 → out/reports/walk_w0_human.json (약 5분)
    python -m sim.walk.human table            # 로봇 목표 프루드 수에서의 사람 값 → out/reports/walk_w0_human_ref.json

자료: 마커 150 Hz(mm, 실험실 좌표 X 앞·Y 위·Z 오른쪽), 좌우로 나뉜 벨트 밑 힘판 두 장 300 Hz(판 1 = 왼발, 판 2 = 오른발), 걸음 주기로
정규화한 관절각(ang)·모멘트와 일률(knt). 트레드밀 속도 T01~T08 = 편한 속도(무차원)의 40~145%.
바꾸는 방법:
- 좌표: 세계 (x 앞, y 왼쪽, z 위) = (X, −Z, Y) ÷ 1000. 벨트가 서 있는 좌표로 옮긴다(x에 벨트 속도 × 시간을 더한다).
- 발: 뒤꿈치·발허리뼈(MT1·MT5) 마커로 발 좌표(원점 뒤꿈치 마커, x = 뒤꿈치 → 발허리 가운데). 발이 평평할 때의 기운 각을 0으로 맞춘다.
  발 길이 = 키 × 0.152(Winter), 발허리 앞쪽은 마커가 없어 이 값으로 잡는다.
- 발마다 바닥 반력: 판 하나가 발 하나다. 발이 떠 있을 때의 값(영점 치우침)을 빼고, 떠 있는 동안은 0으로 둔다.
- 무게중심: 낮은 주파수는 골반(ASIS·PSIS 가운데), 높은 주파수는 바닥 반력을 두 번 적분한 값(Cavagna) — 경계 주파수 f_c.
- 무릎 각·발목 일률: 걸음 주기로 정규화한 평균 곡선(ang·knt)을 발마다 걸음 위상에 맞춰 편다.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import multiprocessing as mp
import re
import time
import urllib.request
import zipfile

import numpy as np

from cad import ROOT
from sim import walk
from sim.walk import metrics as M

DIR = ROOT / "vendor" / "fukuchi2018"
ASCII = DIR / "ascii"
FILES = {
    "WBDSinfo.csv": ("https://ndownloader.figshare.com/files/68504641", "35bc5abde86db7cd56532e2605adb138"),
    "WBDSascii.zip": ("https://ndownloader.figshare.com/files/68194516", "75d2be58331b3a0610b478572929651f"),
}
OUT = ROOT / "out" / "reports" / "walk_w0_human.json"
REF = ROOT / "out" / "reports" / "walk_w0_human_ref.json"
FS = 150.0
GRAV = 9.81
SIDES = {"l": "L", "r": "R"}
KEEP = ("speed", "froude", "step_time", "step_length_L", "step_width_L", "double_support_ratio", "stance_ratio", "sway_L", "bob_L",
        "midstance_knee_deg", "heel_strike_ratio", "toe_off_ratio", "ic_cop_u", "to_cop_u", "clearance_pass_L", "mtc_L", "fall_ratio",
        "capture_bx", "capture_by", "capture_err_x_L", "capture_err_y_L", "placement_r2_x", "placement_r2_y", "push_ratio", "push_peak",
        "push_onset_s", "push_before_ratio", "n_steps", "com_height")


def _md5(path) -> str:
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def fetch(log=print):
    DIR.mkdir(parents=True, exist_ok=True)
    for name, (url, md5) in FILES.items():
        p = DIR / name
        if not p.exists() or _md5(p) != md5:
            log(f"받는 중: {name}")
            urllib.request.urlretrieve(url, p)
        if _md5(p) != md5:
            raise RuntimeError(f"{name} md5가 다르다")
    ASCII.mkdir(exist_ok=True)
    pat = re.compile(r"^51subjs/(WBDS\d\d(walkT\d\d(mkr|grf|ang|knt)|static\d)\.txt)$")
    n = 0
    with zipfile.ZipFile(DIR / "WBDSascii.zip") as z:
        for info in z.infolist():
            m = pat.match(info.filename)
            if m:
                out = ASCII / m.group(1)
                if not out.exists():
                    out.write_bytes(z.read(info))
                n += 1
    log(f"{ASCII}: 파일 {n}개")


def info_rows() -> list:
    with open(DIR / "WBDSinfo.csv", encoding="utf-8-sig") as f:
        return [r for r in csv.DictReader(f) if re.search(r"walkT\d\dmkr\.txt$", r["FileName"])]


def _table(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        head = f.readline().rstrip("\n").split("\t")
    data = np.genfromtxt(path, delimiter="\t", skip_header=1)
    return head, data


def _lab(v):
    """실험실 (X 앞, Y 위, Z 오른쪽) mm → 세계 (x 앞, y 왼쪽, z 위) m."""
    return np.column_stack([v[:, 0], -v[:, 2], v[:, 1]]) / 1000.0


def _fill(a):
    """빠진 표본(nan)을 이웃 값으로 잇는다."""
    out = a.copy()
    idx = np.arange(len(a))
    for c in range(a.shape[1]):
        ok = np.isfinite(a[:, c])
        if ok.any() and not ok.all():
            out[:, c] = np.interp(idx, idx[ok], a[ok, c])
    return out


def _split(x, fc, fs):
    """신호의 낮은(< fc)·높은 주파수 성분."""
    X = np.fft.rfft(x, axis=0)
    f = np.fft.rfftfreq(len(x), 1.0 / fs)
    lo = X.copy()
    lo[f >= fc] = 0
    low = np.fft.irfft(lo, len(x), axis=0)
    return low, x - low


def _integrate_hp(a, fc, fs):
    """가속도 → 높은 주파수(≥ fc)의 속도와 위치(주파수 영역 적분)."""
    A = np.fft.rfft(a - a.mean(axis=0), axis=0)
    f = np.fft.rfftfreq(len(a), 1.0 / fs)
    w = 2 * math.pi * f
    V, X = np.zeros_like(A), np.zeros_like(A)
    k = f >= fc
    V[k] = A[k] / (1j * w[k, None])
    X[k] = -A[k] / (w[k, None] ** 2)
    return np.fft.irfft(V, len(a), axis=0), np.fft.irfft(X, len(a), axis=0)


def load_trial(row: dict, cfg: dict | None = None) -> M.GaitLog:
    """정보 표의 한 줄(트레드밀 시도) → GaitLog."""
    C = walk.cfg()
    hc = C["human_data"]
    base = row["FileName"][:-7]                                    # WBDS01walkT02
    speed = float(row["GaitSpeed(m/s)"])
    height = float(row["Height"]) / 100.0
    leg = float(row["LegLength"])
    head, mk = _table(ASCII / f"{base}mkr.txt")
    _h, gf = _table(ASCII / f"{base}grf.txt")
    n = min(len(mk), len(gf) // 2)
    mk, gf = mk[:n], gf[:2 * n].reshape(n, 2, -1).mean(axis=1)     # 힘 300 Hz → 150 Hz
    t = np.arange(n) / FS
    col = {name: i for i, name in enumerate(head)}

    def marker(name):
        i = col[name + "X"]
        return _fill(_lab(mk[:, i:i + 3]))

    # ---- 발(뒤꿈치, 발허리뼈 MT1·MT5 가운데)
    foot = {}
    for s, S in SIDES.items():
        heel, m1, m5 = marker(f"{S}.Heel"), marker(f"{S}.MT1"), marker(f"{S}.MT5")
        foot[s] = {"heel": heel, "mt": (m1 + m5) / 2}
    low = {s: np.minimum(foot[s]["heel"][:, 2], foot[s]["mt"][:, 2]) for s in SIDES}
    floor = {s: float(np.percentile(low[s], 5)) for s in SIDES}
    # ---- 힘판: 벨트가 좌우로 나뉜 트레드밀이다 — 판 1 = 왼발, 판 2 = 오른발(압력 중심 옆 위치로 확인). 힘은 사람이 받는 힘(실험실 축).
    #      발이 떠 있는 동안의 값(영점 치우침 — 시도 하나에서 약 −35 N)을 빼고, 떠 있는 동안은 0으로 둔다.
    grf, cop = {}, {}
    for p, s in ((0, "l"), (1, "r")):
        F = np.column_stack([gf[:, 1 + 7 * p], -gf[:, 3 + 7 * p], gf[:, 2 + 7 * p]])
        up = low[s] - floor[s] > hc["foot_up_m"]
        air = up & (gf[:, 2 + 7 * p] != 0)                          # 0으로 지워진 표본은 영점 어림에서 뺀다
        if air.sum() > 50:
            F = F - np.median(F[air], axis=0)
        F[up] = 0.0
        F[F[:, 2] < hc["plate_on_n"]] = 0.0
        grf[s] = F
        c2 = np.column_stack([gf[:, 4 + 7 * p], -gf[:, 6 + 7 * p]]) / 1000.0
        cop[s] = np.where(F[:, 2:3] > 0, c2, np.nan)
    Ft = grf["l"] + grf["r"]
    mass = float(np.mean(Ft[:, 2]) / GRAV)
    # ---- 무게중심: 골반(낮은 주파수) + 바닥 반력 두 번 적분(높은 주파수)
    pel = (marker("R.ASIS") + marker("L.ASIS") + marker("R.PSIS") + marker("L.PSIS")) / 4.0
    acc = Ft / mass - np.array([0.0, 0.0, GRAV])
    fc = hc["com_fc_hz"]
    p_lo, p_hi = _split(pel, fc, FS)
    v_hi, x_hi = _integrate_hp(acc, fc, FS)
    com = p_lo + x_hi
    vel = np.gradient(p_lo, 1.0 / FS, axis=0) + v_hi
    # ---- 벨트가 서 있는 좌표로
    shift = speed * t
    com[:, 0] += shift
    vel[:, 0] += speed
    R, pos = {}, {}
    foot_len = hc["foot_len_h"] * height
    sole = {}
    mask0 = {s: M.debounce(M.contact_mask(grf[s][:, 2], mass * GRAV, 0.05, 0.02), 3, 3) for s in SIDES}
    for s in SIDES:
        heel, mt = foot[s]["heel"].copy(), foot[s]["mt"].copy()
        d = mt - heel
        d /= np.linalg.norm(d, axis=1)[:, None]
        hd = d[:, :2] / np.linalg.norm(d[:, :2], axis=1)[:, None]
        el = np.arcsin(np.clip(d[:, 2], -1, 1))                    # 뒤꿈치 → 발허리 선이 수평 위로 든 각
        # 평평할 때(그 발만 디딘 구간의 가운데 60%)의 각을 0으로
        other = "r" if s == "l" else "l"
        flat = []
        for k0, k1 in M.runs(mask0[s] & ~mask0[other]):
            w = k1 - k0
            flat += list(range(k0 + w // 5, k1 - w // 5))
        el0 = float(np.median(el[flat])) if flat else float(np.median(el[mask0[s]]))
        hz = float(np.median(heel[flat, 2])) if flat else float(np.percentile(heel[:, 2], 5))
        p_ = el - el0                                               # 발끝을 든 각(+)
        ex = np.column_stack([np.cos(p_) * hd[:, 0], np.cos(p_) * hd[:, 1], np.sin(p_)])
        ey = np.column_stack([-hd[:, 1], hd[:, 0], np.zeros(n)])
        ez = np.cross(ex, ey)
        R[s] = np.stack([ex, ey, ez], axis=2)
        heel[:, 0] += shift
        pos[s] = heel
        cop[s][:, 0] += shift
        sole[s] = (-hc["heel_back_m"], -hc["heel_back_m"] + foot_len, -hc["foot_half_w_m"], hc["foot_half_w_m"], -(hz - floor[s]))
    floor_z = float(np.mean([floor[s] for s in SIDES]))
    com_z_fix = hc["com_height_L"] * leg - float(np.mean(com[:, 2] - floor_z))   # 무게중심 높이를 다리 길이의 일정 비로(골반 마커는 조금 낮다)
    com[:, 2] += com_z_fix
    lg = M.GaitLog(t=t, com=com, com_vel=vel, foot_pos=pos, foot_R=R, grf=grf, cop=cop, mass=mass, leg=leg, sole=sole, floor_z=floor_z,
                   meta={"file": base, "speed": speed, "height": height, "subject": int(row["Subject"]), "group": row["AgeGroup"]})
    # ---- 걸음 주기로 정규화한 곡선(무릎 굽힘 deg, 발목 일률 W/kg)을 발마다 걸음 위상에 맞춰 편다
    ha, ang = _table(ASCII / f"{base}ang.txt")
    hk, knt = _table(ASCII / f"{base}knt.txt")
    steps, mask = M.find_steps(lg, 0.05, 0.02, 0.02, 0.02)
    knee, power = {}, {}
    for s, S in SIDES.items():
        ks = sorted(st.k_ic for st in steps if st.side == s)
        phase = np.full(n, np.nan)
        for a, b in zip(ks[:-1], ks[1:]):
            phase[a:b] = np.linspace(0.0, 100.0, b - a, endpoint=False)
        ok = np.isfinite(phase)
        kc, pc = ang[:, ha.index(f"{S}KneeAngleZ")], knt[:, hk.index(f"{S}AnklePower")]
        knee[s] = np.where(ok, np.radians(np.interp(np.nan_to_num(phase), np.arange(101), kc)), np.nan)
        power[s] = np.where(ok, mass * np.interp(np.nan_to_num(phase), np.arange(101), pc), 0.0)
    lg.knee, lg.ankle_power = knee, power
    return lg


def one(row):
    C = walk.cfg()
    try:
        lg = load_trial(row)
        m = M.analyze(lg, {**C["metrics"], **C["human_data"]["metrics"]})
    except Exception as e:                                           # 빠진 파일·마커는 건너뛰고 적는다
        return {"file": row["FileName"], "error": f"{type(e).__name__}: {e}"[:120]}
    out = {"file": row["FileName"], "subject": int(row["Subject"]), "group": row["AgeGroup"], "trial": row["FileName"][10:13],
           "belt": float(row["GaitSpeed(m/s)"]), "leg": float(row["LegLength"]), "mass_force": round(lg.mass, 2), "mass_info": float(row["Mass"]),
           "hands": row["TreadHands"], "ok": bool(m.get("ok"))}
    if m.get("ok"):
        out["m"] = {k: (None if m.get(k) is None or (isinstance(m[k], float) and not math.isfinite(m[k])) else round(float(m[k]), 5))
                    for k in KEEP if k in m}
        out["froude_belt"] = round(out["belt"] ** 2 / (GRAV * out["leg"]), 5)
    return out


def run(jobs=8, log=print):
    rows = info_rows()
    t0 = time.time()
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(one, rows, chunksize=4)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"source": "Fukuchi 2018 (figshare 5722711 v6, CC BY 4.0)", "trials": res}, ensure_ascii=False))
    bad = [r for r in res if r.get("error") or not r.get("ok")]
    log(f"시도 {len(res)}개 중 계산 {len(res) - len(bad)}개 ({time.time() - t0:.0f}s) → {OUT}")
    for r in bad[:10]:
        log(f"  빠짐: {r['file']} {r.get('error', '걸음이 모자람')}")
    return res


def at_froude(res, fr: float, group: str | None = "Young", keys=KEEP) -> dict:
    """사람마다 프루드 수에 대해 선형으로 이어(가까운 두 속도 사이) fr에서의 값 → 가운데 값·사분위. 범위 밖 사람은 뺀다."""
    by = {}
    for r in res:
        if r.get("ok") and (group is None or r["group"] == group) and r.get("hands") != "Yes":
            by.setdefault(r["subject"], []).append(r)
    out = {}
    for k in keys:
        vals = []
        for rs in by.values():
            pts = sorted((r["froude_belt"], r["m"][k]) for r in rs if r["m"].get(k) is not None)
            if len(pts) < 2 or not (pts[0][0] <= fr <= pts[-1][0]):
                continue
            vals.append(float(np.interp(fr, [p[0] for p in pts], [p[1] for p in pts])))
        if vals:
            q = np.percentile(vals, [25, 50, 75])
            out[k] = {"median": round(float(q[1]), 5), "q25": round(float(q[0]), 5), "q75": round(float(q[2]), 5), "n": len(vals)}
    return out


def table(log=print):
    C = walk.cfg()
    res = json.loads(OUT.read_text())["trials"]
    L = C["robot"]["leg_m"]
    out = {"source": "Fukuchi 2018 (figshare 5722711 v6, CC BY 4.0)", "robot_leg_m": L, "at": {}}
    for name, v in (("target", C["targets"]["speed"]), ("target2", C["targets"]["speed2"]), ("now", 0.10), ("ceiling_now", 0.18)):
        fr = v * v / (GRAV * L)
        out["at"][name] = {"robot_speed": v, "froude": round(fr, 4), "young": at_froude(res, fr, "Young"), "older": at_froude(res, fr, "Older")}
    REF.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    y = out["at"]["target"]["young"]
    log(f"로봇 {C['targets']['speed']} m/s와 같은 프루드 수 {out['at']['target']['froude']}에서 젊은 어른 가운데 값(사분위):")
    for k in ("step_length_L", "step_width_L", "sway_L", "bob_L", "midstance_knee_deg", "heel_strike_ratio", "toe_off_ratio", "mtc_L",
              "clearance_pass_L", "stance_ratio", "double_support_ratio", "fall_ratio", "capture_err_x_L", "capture_err_y_L",
              "placement_r2_x", "placement_r2_y", "push_peak", "push_onset_s", "push_before_ratio"):
        if k in y:
            log(f"  {k:22s} {y[k]['median']:8.4f}  ({y[k]['q25']:.4f} ~ {y[k]['q75']:.4f}, {y[k]['n']}명)")
    log(f"→ {REF}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("fetch", "run", "table"))
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    if a.cmd == "fetch":
        fetch()
    elif a.cmd == "run":
        run(a.jobs)
        table()
    else:
        table()


if __name__ == "__main__":
    main()
