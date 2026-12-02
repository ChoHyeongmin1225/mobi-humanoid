"""몸짓·트윈 보고서 페이지(단계 4-3) — 원고에 숫자·표·영상을 끼워 Artifact로 올릴 폴더를 만든다.

    python -m sim.twin.page            # → out/twin_page/index.html + vid/ + img/ + files.json + preview.html(로컬 확인용)

원고(글·모양·그림 코드)는 web/twin/index.html이다. 결과 숫자(표·세어 본 값)는 원고에 손으로 적지 않고 여기서 끼운다
(설명에 나오는 설계 값 — 인사 25°, 반사 각 45° 등 — 은 보고서 docs/reports/stage43.md와 같게 원고에 적혀 있다):
    {{n:이름}}                      숫자 하나(nums)
    {{rows:이름}}                   표의 줄(ROWS)
    {{clip:이름|모양|제목|설명}}      트윈 영상 out/twin/<이름>.mp4 + .jpg(없으면 `python -m sim.twin.twin all`로 먼저 만든다)
    {{DATA}}                        그림 자료 — 30.00°를 보라는 GAZE에 보드가 내는 목 목표 각(옛 식 · 새 식, 펌웨어와 같은 단정밀도)
값의 출처: docs/reports/stage43/summary.json(이 단계) · docs/reports/stage41/summary.json(앞 단계). 원고의 글이 말하는 사실('넘어짐 0' 등)은
check()가 요약과 대조한다 — 결과가 달라지면 페이지를 만들지 않고 멈춘다.
"""
from __future__ import annotations

import html
import json
import math
import re
import shutil
from pathlib import Path

import numpy as np
import yaml

from cad import ROOT
from cad.params import load

SRC = ROOT / "software" / "web" / "twin" / "index.html"
OUT = ROOT / "out" / "twin_page"
VID = ROOT / "out" / "twin"
FIG = ROOT / "docs" / "reports" / "stage43"
S41 = ROOT / "docs" / "reports" / "stage41" / "summary.json"
KO = {"wave": "흔들기", "point": "가리키기", "hug": "안기", "bow": "인사", "nod": "끄덕임", "talk": "말할 때"}
GAZE_KO = {"look_lr": "좌우로 끝까지 보기", "nod": "끄덕이기(15°씩 세 번)", "look_up_turn": "고개를 젖히며 돌리기", "tilt_full": "끝까지 숙였다 끝까지 들기",
           "track": "움직이는 사람 따라 보기(12초)", "nod+sweep": "좌우로 끝까지 보며 끄덕임 몸짓", "bow+sweep": "좌우로 끝까지 보며 인사 몸짓",
           "nod+tilt sweep": "위아래로 끝까지 보며 끄덕임 몸짓(같은 축)", "walk+track+nod": "걸으며 따라 보고 끄덕임 몸짓"}
F = np.float32


def summary() -> dict:
    return json.loads((FIG / "summary.json").read_text(encoding="utf-8"))


def num(v, d: int = 0) -> str:
    return f"{v:,.{d}f}".replace("-", "−")


def pair(v, d: int, unit: str = "") -> str:
    """[가운데, 가장 나쁜 값] → '가운데 · 가장 나쁜 값 단위'."""
    return f"{num(v[0], d)} · {num(v[1], d)}" + (f" {unit}" if unit else "")


# ---------------------------------------------------------------- 시선 프로파일(그림 자료)
def _old_step(x, u, g, vmax, a, dt):
    """4-1의 Gaze::step(커밋 1204e63 앞의 firmware/core/robot.cpp) 그대로 — 한 축, 단정밀도. '멈출 거리 안에 들어오면 줄인다'."""
    e = F(g - x)
    if abs(e) < F(1e-9) and abs(u) < F(1e-9):
        return g, u
    s = (F(1) if e > 0 else F(-1)) if abs(e) > F(1e-12) else (F(-1) if u > 0 else F(1))
    stop = F(F(u * u) / F(F(2) * a))
    if F(u * s) > 0 and abs(e) <= F(stop + F(abs(u) * dt)):
        un = F(u - F(F(s * a) * dt))
        if F(un * s) < 0:
            un = F(0)
    else:
        un = F(min(max(F(u + F(F(s * a) * dt)), -vmax), vmax))
    xn = F(x + F(F(F(0.5) * F(u + un)) * dt))
    if F(F(g - xn) * s) < 0 or (abs(F(g - xn)) < F(F(a * dt) * dt) and abs(un) < F(a * dt)):
        xn, un = g, F(0)
    return xn, un


def _new_step(x, u, g, vmax, a, dt):
    """지금의 Gaze::step 그대로 — 한 축, 단정밀도(배정밀도 기준은 sim.sil.gaze.profile_step)."""
    adt = F(a * dt)
    h = F(F(0.5) * adt)
    e = F(g - x)
    s = F(1) if e >= 0 else F(-1)
    d = abs(e)
    v = F(u * s)
    if v >= 0 and v <= F(adt * F(1.0001)) and d <= F(F(F(F(0.5) * v) * dt) + F(1e-9)):
        return g, F(0)
    arg = F(F(h * h) + F(F(F(2) * a) * F(d - F(F(F(0.5) * v) * dt))))
    cap = F(np.sqrt(arg) - h) if arg > 0 else F(0)
    vn = F(v + adt)
    if vn > vmax:
        vn = vmax
    if vn > cap:
        vn = cap
    if vn < F(v - adt):
        vn = F(v - adt)
    return F(x + F(F(F(s * F(0.5)) * F(v + vn)) * dt)), F(s * vn)


def profile(goal_cdeg: int = 3000, seconds: float = 1.6) -> dict:
    """GAZE [goal_cdeg × 0.01°]를 받은 보드가 주기마다 내는 목 목표 각(°) — 옛 식과 새 식. 값·주기는 펌웨어가 쓰는 것과 같게 만든다
    (params neck.gaze, firmware/config.yaml의 주기 — firmware/gen/config_data.h의 CFG_GAZE_V·CFG_GAZE_A·CFG_CYCLE_US·CFG_POLICY_DIV)."""
    P = load()
    C = yaml.safe_load((ROOT / "software" / "firmware" / "config.yaml").read_text(encoding="utf-8"))
    vmax, a = F(math.radians(float(P.neck.gaze.v_max_dps))), F(math.radians(float(P.neck.gaze.a_max_dps2)))
    dt = F(F(F(1e-6) * F(round(1e6 / C["cycle_hz"]))) * F(int(C["policy_div"])))
    g = F(F(1.745329252e-4) * F(goal_cdeg))                   # robot.cpp의 GAZE 풀이와 같은 곱
    n = int(round(seconds / float(dt)))
    out = {"goal": goal_cdeg / 100.0, "dt": round(float(dt), 4), "t": [round(i * float(dt), 4) for i in range(n + 1)]}
    for name, step in (("old", _old_step), ("new", _new_step)):
        x, u, xs = F(0), F(0), [0.0]
        for _ in range(n):
            x, u = step(x, u, g, vmax, a, dt)
            xs.append(round(math.degrees(float(x)), 3))
        out[name] = xs
    new, old, goal = out["new"], out["old"], out["goal"]
    k = next(i for i, v in enumerate(new) if abs(v - goal) < 1e-3)
    assert all(abs(v - goal) < 1e-3 for v in new[k:]), "새 식이 목표에 멎지 않는다"
    tail = old[n // 2:]
    lo, hi = min(tail), max(tail)
    assert hi - lo > 1.0, "옛 식이 이 목표에서는 멎는다 — 그림이 보여 주려는 것이 없다"
    period = next(p for p in range(1, n // 4) if all(abs(old[i] - old[i + p]) < 1e-3 for i in range(n // 2, n - p)))
    out.update(settle_s=round(k * float(dt), 4), lo=lo, hi=hi, period_s=round(period * float(dt), 4))
    return out


# ---------------------------------------------------------------- 숫자·표
def check(S: dict) -> None:
    """원고의 글이 고정해 말하는 사실을 요약과 대조한다."""
    g, f, r4 = S["gestures"], S["gesture_falls"], S["regression_4_1"]
    assert all(p["blocked"] == 0 and p["abort_blocked"] == 0 for p in g["paths"]), "길 검사에 걸린 자세가 있다"
    rnd = [r for s in g["summary"].values() for r in s["random"].values()]
    assert all(r["fell"] == 0 and r["reflex"] == 0 and r["mon_blocked"] == 0 and r["gate_pass"] == r["n"] for r in rnd), "무작위 벌에 넘어짐·반사·감시 막음·게이트 미달이 있다"
    assert all(n["ok"] and n["mon_blocked"] == 0 and n["gate_pass"] for s in g["summary"].values() for n in s["nominal"].values()), "이름값 벌이 통과하지 못했다"
    t = f["total"]
    assert t["screen_first"] == 0 and t["screen_first_spec"] == 0 and t["reflex"] == t["fell"], "몸짓 도중 넘어짐에서 화면이 먼저 닿았거나 반사가 빠졌다"
    assert S["shutdown"]["before_after_25"]["after"]["monitor_blocked_cases"] == 0, "끄기 동작에서 버려진 목표가 있다"
    assert r4["falls"]["screen_first"] == 0 and r4["robust"]["fell_under"] == 0 and r4["sweep"]["fell"] == 0, "앞 단계 결과가 달라졌다"
    assert all(r["ok"] and r["mon_blocked"] == 0 and r["phone_x3"] < S["gaze"]["limit"]["phone_n"] and r["neck_worst"] < 1.0 for r in S["gaze"]["rows"] if "ok" in r), "고개 동작이 한도를 넘는다"


def nums(S: dict, prof: dict) -> dict:
    g, f = S["gestures"], S["gesture_falls"]
    rnd = [r for s in g["summary"].values() for r in s["random"].values()]
    lat = next(r for r in S["gaze"]["rows"] if r["name"] == "latency")["to_motion_ms"]
    by, under = f["by_set"], f["under_rate_min"]
    return {
        "path_n": num(sum(p["samples"] for p in g["paths"])),
        "abort_n": num(sum(p["abort_samples"] for p in g["paths"])),
        "rand_n": num(sum(r["n"] for r in rnd)),
        "rand_worst_pct": num(100 * max(r["worst_max"] for r in rnd)),
        "fall_n": num(f["total"]["n"]),
        "fall_fell": num(f["total"]["fell"]),
        "weak_under": f'{by["bow:weak"]["fell"]}번 가운데 {under["bow:weak"]}번',
        "slow_under": f'{by["bow:slow"]["fell"]}번 가운데 {under["bow:slow"]}번',
        "lat_mv": f'{lat["min"]:.0f}~{lat["max"]:.0f}',
        "bow_tilt": num(max(r["tilt_max"] for r in g["summary"]["bow:0"]["random"].values()), 1),
        "rate_max": num(100 * max(g["peak_rate_150"].values())),
        "bow_tilt_nominal": num(g["summary"]["bow:0"]["nominal"]["100"]["tilt_max_deg"]),
        "overlap_dps": num(next(r for r in S["gaze"]["rows"] if r["name"] == "nod+tilt sweep")["neck_v_dps"][1]),
        "shut_phone_max": num(S["shutdown"]["before_after_25"]["after"]["phone_n"][1], 1),
        "shut_phone_x3": num(3 * S["shutdown"]["before_after_25"]["after"]["phone_n"][1], 1),
        "sketch": num(S["regression_4_1"]["sketch_bytes"]["opencr"]),
        "prof_goal": num(prof["goal"]),
        "prof_settle": num(prof["settle_s"], 2),
        "prof_ripple": num((prof["hi"] - prof["lo"]) / 2, 1),
        "prof_period": num(prof["period_s"], 2),
    }


def rows_gestures(S: dict) -> str:
    out = []
    for name, ko in KO.items():
        s = S["gestures"]["summary"][f"{name}:0"]
        nm, rd = s["nominal"], list(s["random"].values())
        ratios = " · ".join(num(nm[k]["worst"], 2) for k in ("50", "100", "150"))
        out.append(f'<tr><th>{ko}</th><td>{num(nm["100"]["seconds"], 1)}초</td><td>{ratios}</td><td>{num(max(r["worst_max"] for r in rd), 2)}</td>'
                   f'<td>{sum(r["fell"] for r in rd)} / {sum(r["n"] for r in rd)}</td><td>{num(max(r["tilt_max"] for r in rd), 1)}°</td>'
                   f'<td>{num(max(r["phone_x3_max"] for r in rd), 1)} N</td></tr>')
    return "".join(out)


def rows_falls(S: dict) -> str:
    f = S["gesture_falls"]
    by = f["by_set"]
    groups = [(ko, [k for k in by if k.split(":")[0] == name and k.split(":")[1].isdigit()]) for name, ko in KO.items()]
    groups += [("인사 · 약하게 밀기", ["bow:weak"]), ("인사 · 천천히 밀기", ["bow:slow"])]
    assert sorted(k for _l, ks in groups for k in ks) == sorted(by), "넘어짐 묶음의 이름이 달라졌다"
    out, tot = [], [0, 0, 0, 0]
    for label, keys in groups:
        v = [sum(by[k][c] for k in keys) for c in ("n", "fell", "reflex", "screen_first_spec")]
        tot = [a + b for a, b in zip(tot, v)]
        out.append(f"<tr><th>{label}</th><td>{v[0]}</td><td>{v[1]}</td><td>{v[2]}</td><td>{v[3]}</td></tr>")
    t = f["total"]
    assert tot == [t["n"], t["fell"], t["reflex"], t["screen_first_spec"]], "넘어짐 묶음의 합이 요약과 다르다"
    out.append(f'<tr class="sum"><th>모두</th><td>{tot[0]}</td><td>{tot[1]}</td><td>{tot[2]}</td><td>{tot[3]}</td></tr>')
    return "".join(out)


def rows_gaze(S: dict) -> str:
    rows = [r for r in S["gaze"]["rows"] if "neck_v_dps" in r]
    assert [r["name"] for r in rows] == list(GAZE_KO), "고개 동작의 이름이 달라졌다"
    return "".join(f'<tr><th>{GAZE_KO[r["name"]]}</th><td>{num(r["neck_v_dps"][0])} · {num(r["neck_v_dps"][1])}</td><td>{num(r["neck_worst"], 2)}</td>'
                   f'<td>{num(r["phone_x3"], 1)} N</td></tr>' for r in rows)


def rows_shutdown(S: dict) -> str:
    ba = S["shutdown"]["before_after_25"]
    b, a = ba["before"], ba["after"]
    rows = [
        ("부품끼리 닿을 자세라 버려진 목표", f'{b["monitor_blocked_cases"]}가지 조건에서 나옴', f'<b>{a["monitor_blocked_cases"]}</b>'),
        ("끝에 몸통이 내려가는 속도", pair(b["final_drop_mm_s"], 0, "mm/s"), f'<b>{pair(a["final_drop_mm_s"], 0, "mm/s")}</b>'),
        ("그때 바닥이 받는 힘", pair(b["final_floor_n"], 0, "N"), f'<b>{pair(a["final_floor_n"], 0, "N")}</b>'),
        ("그때 폰이 받는 힘<small>× 3이 10 N 아래여야 합니다</small>", pair(b["final_phone_n"], 1, "N"), f'<b>{pair(a["final_phone_n"], 1, "N")}</b>'),
        ("동작 전체에서 폰이 받는 힘", pair(b["phone_n"], 1, "N"), pair(a["phone_n"], 1, "N")),
        ("서보 토크 비(순간)<small>1 아래가 기준</small>", pair(b["torque_ratio"], 2), pair(a["torque_ratio"], 2)),
        ("걸리는 시간", f'{num(b["seconds"])}초', f'{num(a["seconds"])}초'),
    ]
    return "".join(f"<tr><th>{k}</th><td>{x}</td><td>{y}</td></tr>" for k, x, y in rows)


def rows_check(S: dict) -> str:
    r, p = S["regression_4_1"], json.loads(S41.read_text(encoding="utf-8"))
    t0 = [x["t_180"] for x in p["sil_sweep"]["turn"]]
    t1 = r["sweep"]["t_180"]
    sg0, sg1 = p["stand_gate"], r["stand_gate"]
    rows = [
        (f'넘어짐 {num(r["falls"]["n"])}번 — 화면이 먼저 닿음', p["falls"]["total"]["screen_first"], r["falls"]["screen_first"]),
        (f'손으로 들어 기울인 {r["lifts_n"]}번 — 반사가 잘못 켜짐', p["lifts"]["reflex_slow"], r["lifts_n"] - r["lifts_no_reflex"]),
        (f'서기 {sg1["n"]}가지 조건 — 버틴 수', sg0["fw_ok"], sg1["fw_ok"]),
        (f'밀고 흔든 걷기 {num(r["robust"]["n"])}회 — 넘어짐', p["sil_robust"]["fell"], r["robust"]["fell"]),
        (f'그 가운데 약하게({r["robust"]["push_max_ns"]} N·s 아래) 밀린 {r["robust"]["n_under"]}회 — 넘어짐', p["sil_robust"]["fell_walking_under"], r["robust"]["fell_under"]),
        (f'속도를 바꿔 걷기·돌기 {r["sweep"]["n"]}번 — 넘어짐', p["sil_sweep"]["fell"], r["sweep"]["fell"]),
        ("180° 돌아서는 시간", f"{min(t0):.2f}~{max(t0):.2f}초", f"{min(t1):.2f}~{max(t1):.2f}초"),
    ]
    return "".join(f"<tr><th>{k}</th><td>{x}</td><td>{y}</td></tr>" for k, x, y in rows)


ROWS = {"gestures": rows_gestures, "falls": rows_falls, "gaze": rows_gaze, "shutdown": rows_shutdown, "check": rows_check}


def clip(name: str, kind: str, title: str, caption: str) -> str:
    cls = "clip" + (f" {kind}" if kind else "")
    return (f'<figure class="{cls}"><video controls preload="none" playsinline muted loop poster="vid/{name}.jpg" src="vid/{name}.mp4"></video>'
            f"<figcaption><b>{html.escape(title)}</b>{html.escape(caption)}</figcaption></figure>")


def fill(src: str | None = None) -> tuple:
    """원고에 숫자·표·영상 자리를 끼운다 → (페이지 html, 쓴 영상 이름, 쓴 그림 파일 이름). 파일은 만들지 않는다."""
    S = summary()
    check(S)
    prof = profile()
    N = nums(S, prof)
    page = SRC.read_text(encoding="utf-8") if src is None else src
    clips = []

    def put_clip(m):
        clips.append(m.group(1))
        return clip(m.group(1), m.group(2), m.group(3), m.group(4))
    page = re.sub(r"\{\{clip:([a-z0-9_]+)\|([a-z ]*)\|([^|}]*)\|([^}]*)\}\}", put_clip, page)
    page = re.sub(r"\{\{rows:([a-z]+)\}\}", lambda m: ROWS[m.group(1)](S), page)
    missing = sorted(set(re.findall(r"\{\{n:([a-z0-9_]+)\}\}", page)) - set(N))
    assert not missing, f"원고가 모르는 숫자를 쓴다: {missing}"
    page = re.sub(r"\{\{n:([a-z0-9_]+)\}\}", lambda m: N[m.group(1)], page)
    data = {"profile": {k: prof[k] for k in ("goal", "dt", "t", "old", "new", "settle_s", "lo", "hi", "period_s")}}
    page = page.replace("{{DATA}}", json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/"))
    left = re.findall(r"\{\{[^{}]*\}\}", page)
    assert not left, f"채우지 못한 자리: {left}"
    imgs = sorted(set(re.findall(r'src="img/([A-Za-z0-9_.-]+)"', page)))
    return page, clips, imgs


def build(out: Path = OUT, log=print) -> Path:
    page, clips, imgs = fill()
    files = []
    (out / "vid").mkdir(parents=True, exist_ok=True)
    for n in sorted(set(clips)):
        for f in (f"{n}.mp4", f"{n}.jpg"):
            assert (VID / f).exists(), f"{VID / f}가 없다 — `python -m sim.twin.twin {n}`으로 먼저 만든다"
            shutil.copy2(VID / f, out / "vid" / f)
            files.append(f"vid/{f}")
    (out / "img").mkdir(parents=True, exist_ok=True)
    for f in imgs:                                            # 보고서의 그림(docs/reports/stage43)
        shutil.copy2(FIG / f, out / "img" / f)
        files.append(f"img/{f}")
    for d in ("vid", "img"):                                  # 쓰지 않는 파일은 지운다(올릴 목록과 맞춘다)
        for p in (out / d).iterdir():
            if f"{d}/{p.name}" not in files:
                p.unlink()
    (out / "index.html").write_text(page, encoding="utf-8")
    (out / "files.json").write_text(json.dumps(files, ensure_ascii=False, indent=1), encoding="utf-8")
    (out / "preview.html").write_text('<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">'
                                      "<style>body{margin:0;font:14px system-ui}img{max-width:100%}[hidden]{display:none!important}</style></head><body>" + page + "</body></html>", encoding="utf-8")
    size = sum((out / f).stat().st_size for f in files) + len(page.encode())
    log(f"[twin page] {out / 'index.html'} — 영상 {len(set(clips))}편, 그림 {len(imgs)}장, 파일 {len(files) + 1}개, 합계 {size / 1e6:.1f} MB")
    return out / "index.html"


if __name__ == "__main__":
    build()
