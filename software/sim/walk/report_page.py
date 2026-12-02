"""'보행 개발 보고' 페이지 만들기 — 개발 내역(docs/reports/walk_devlog.yaml) + 결과(평가 요약 json) + 그림 + 영상을 한 페이지로.

    python -m sim.walk.report_page [--summary 경로] [--figs 그림 폴더]     # → out/walk_report/index.html + img/ + vid/(영상은 sim.walk.video가 만든다)

페이지 원본(글·모양)은 이 파일과 walk_devlog.yaml이고, 숫자는 모두 평가 결과에서 온다. out/은 커밋하지 않는다.
올릴 때: Artifact 주소는 CLAUDE.md의 명령 표 — file_path = out/walk_report/index.html, files = img/·vid/ 전부, root = out/walk_report.
"""
from __future__ import annotations

import argparse
import html
import json
import re
import shutil
import time
from pathlib import Path

import yaml

from cad import ROOT

OUT = ROOT / "out" / "walk_report"
RL = ROOT / "out" / "rl"
DEVLOG = ROOT / "docs" / "reports" / "walk_devlog.yaml"
DESIGN = ROOT / "docs" / "reports" / "walk_design.html"       # 사용자의 설계서를 줄여 옮긴 것('어떤 생각으로 만드나' 칸)
PLANNED = 97                       # W2 65(본 묶음 40 + B1 5 + H5 6 + H3 6 + 얼굴 벌점 변형 6 + 팔 묶기 변형 2) + W3 32(새 조합 16 × 씨앗 2)
COND_COLOR = {"B0": "base", "B1": "base", "B2": "b2", "B3": "b3", "B4": "b4", "B5": "b5"}
FOOT_KO = {"flat": "평발", "rocker": "굴림 발", "toe": "앞꿈치 굴림 발"}
FIGS = (   # 파일 이름, 제목, 풀이
    ("knee.png", "지지 중간 무릎", "한 발로 딛고 선 가운데 순간에 무릎이 얼마나 굽어 있는가. 문서의 목표는 10° 아래, 사람은 4°쯤이다."),
    ("swing_knee.png", "휘두르는 무릎", "발을 앞으로 옮기는 동안 무릎을 가장 많이 굽힌 각."),
    ("speed.png", "명령한 속도와 실제 속도", "대각선 위에 있으면 명령대로 걷는 것이다. 선이 꺾여 내려오는 곳이 그 조건의 천장이다."),
    ("human.png", "사람과 견주기", "로봇 0.30 m/s는 사람의 느린 걸음 0.68 m/s와 같은 프루드 수다. 회색 띠가 사람 자료의 범위다."),
    ("robust.png", "흔들어 본 걸음", "마찰·질량·서보 세기·전압·지연을 흔들고 걷는 중에 한 번 밀었을 때 넘어진 비율(조건마다의 횟수는 그림 제목에)."),
    ("h5.png", "가설 H5 — 뒤뚱거림", "고관절 롤 서보의 토크 한계를 낮추면 몸통을 더 기울여 걷는가."),
    ("h3.png", "가설 H3 — 낙하와 이동 비용", "낙하(포획점이 지지 영역 앞으로 나감)를 늘리면 이동 비용이 주는가."),
    ("learning.png", "학습 곡선", "정책을 고칠수록 속도 추종 보상이 오른다. 세로 선에서 명령 속도 범위가 넓어진다."),
)
FIGS_W3 = (   # W3 그림(docs/reports/walk_w3) — 파일 이름, 제목, 풀이. 페이지에는 img/w3_<이름>으로 싣는다
    ("combos.png", "W3 — 하드웨어 조합마다", "서보 구성(가로) × 발(칸) × 발 간격(색). 옅은 점이 정책(씨앗) 하나, 진한 점이 조합 평균이다. 위는 넘어지지 않고 낸 가장 빠른 속도, 아래는 실제 0.30 m/s로 걸을 때의 이동 비용."),
    ("effects.png", "W3 — 요인의 효과", "서보·발·발 간격을 바꿨을 때의 차와 95% 구간. 구간이 0을 지나면(빈 점) 씨앗만 바꿔도 나오는 차다."),
    ("cost_speed.png", "W3 — 실제 속도와 이동 비용", "요인의 수준마다 명령 여덟 단계의 평균을 이은 것. 세로 선이 관문 G1의 0.30 m/s다."),
)
KIND_KO = {"done": "한 일", "problem": "막힌 것 → 고친 것", "result": "결과", "run": "긴 실행"}
TABLE_KEYS = (("speed", "실제 속도 m/s", 1.0, 3), ("step_length_L", "걸음 길이 ÷ L", 1.0, 2), ("midstance_knee_deg", "지지 중간 무릎 °", 1.0, 1),
              ("swing_knee_peak_deg", "휘두르는 무릎 °", 1.0, 0), ("heel_strike_ratio", "뒤꿈치 닿기", 1.0, 2), ("sway", "옆 흔들림 mm", 1000.0, 1),
              ("fall_ratio", "낙하 비율", 1.0, 2), ("cot", "이동 비용", 1.0, 1), ("face_w_rms_dps", "얼굴 흔들림 °/s", 1.0, 0),
              ("arm_amp_deg", "팔 진폭 °", 1.0, 0), ("arm_lr_corr", "두 팔 상관", 1.0, 2), ("self_contact_ratio", "다리끼리 닿음 %", 100.0, 0),
              ("phone_n", "폰 하중 N", 1.0, 1))
TABLE_SPEEDS = ("0.10", "0.20", "0.30", "0.40")


TAGS = {"arm0": "팔 보상을 넣기 전", "leg0": "다리 형상을 고치기 전", "h5x06": "고관절 롤 한계 0.6배", "h5x08": "고관절 롤 한계 0.8배", "h3p1": "낙하 보상 +1", "h3m1": "낙하 보상 −1", "facew1": "얼굴 각속도 벌점 키움", "armc": "팔을 다리에 묶는 보상", "facew02": "얼굴 각속도 벌점 가볍게(0.2)", "sym0": "좌우 대칭 학습 전"}       # 실행 이름 꼬리표 → 읽는 말


def esc(s) -> str:
    return html.escape(str(s), quote=True)


def _group_label(g: str, e: dict) -> str:
    """묶음 이름을 읽기 쉽게: B3_flat_R3_h5x06 → 'B3 · 평발 · 고관절 롤 한계 0.6배'."""
    m = re.match(r"(B\d)_([a-z]+)(\d+)?_([A-Za-z0-9]+)(?:_(.+?))?(@real)?$", g)
    if not m:
        return g
    cond, kind, sp, opt, tag, real = m.groups()
    if cond == "B0":
        return "B0 지금 걸음 · " + ("실물 값 서보" if g.endswith("sysid") else "사양서 값 서보")
    parts = [cond, FOOT_KO.get(kind, kind)]
    if sp:
        parts.append(f"발 간격 {sp} mm")
    if opt not in ("R3",):
        parts.append({"W1": "고관절 피치 W150", "W2": "고관절 피치·무릎 W150"}.get(opt, opt))
    tags = TAGS
    if tag:
        parts.append(tags.get(tag, tag))
    if real:
        parts.append("실물 서보 한계에서")
    return " · ".join(parts)


def _progress() -> dict:
    """끝난 본 실행 수(시험 실행 빼고)."""
    from sim.walk import w2
    done = w2.runs()                                         # 시험 실행·옮겨 둔 묶음은 세지 않는다(w2.runs와 같은 규칙)
    by = {}
    for n in done:
        by.setdefault(n.split("_")[0], []).append(n)
    return {"done": len(done), "by_cond": {k: len(v) for k, v in sorted(by.items())}}


def _clips() -> list:
    out = []
    for p in sorted((OUT / "vid").glob("*.json")):
        d = json.loads(p.read_text(encoding="utf-8"))
        if (OUT / "vid" / d["file"]).exists():
            out.append(d)
    return out


def _video(c: dict, caption: str) -> str:
    fell = ' <span class="tag bad">넘어짐</span>' if c.get("fell") else ""
    return (f'<figure class="clip"><video controls preload="none" playsinline muted loop poster="vid/{esc(c["poster"])}" src="vid/{esc(c["file"])}"></video>'
            f'<figcaption><span class="dot {COND_COLOR.get(c.get("cond"), "base")}"></span><b>{esc(caption)}</b>{fell}'
            + ("" if c.get("wz") or c.get("stage") == "4-1" else f'<span class="num">명령 {c["vx"]:.2f} → 실제 {c["speed"]:.2f} m/s</span>') + "</figcaption></figure>")   # 도는 영상의 '실제 속도'(끝점까지 곧은 거리)는 뜻이 없어 뺀다


def _videos_html(clips: list) -> str:
    if not clips:
        return '<p class="empty">영상은 학습이 끝나는 대로 올린다.</p>'
    s41 = sorted((c for c in clips if c.get("stage") == "4-1"), key=lambda c: c.get("order", 0))      # 단계 4-1(sim.sil.video) — 펌웨어가 움직인 시뮬과 정책 앞뒤
    clips = [c for c in clips if c.get("stage") != "4-1"]
    prog = [c for c in clips if c.get("iter")]
    main = [c for c in clips if not c.get("iter")]
    order = {"B0": 0, "B1": 1, "B2": 2, "B3": 3, "B4": 4, "B5": 5}
    main.sort(key=lambda c: (order.get(c.get("cond"), 9), c.get("foot", ""), "try" in c["name"], bool(c.get("wz")), c["vx"]))
    parts = []
    if s41:
        fw = [c for c in s41 if c["scene"].startswith("fw_")]
        pol = [c for c in s41 if c["scene"].startswith("pol_")]
        parts.append('<h3>단계 4-1 — 펌웨어가 움직인 시뮬(SIL)</h3>'
                     '<p class="note">판단과 서보 통신을 펌웨어 코드가 한 것이다. 아래 띠 둘째 줄에 펌웨어 상태가 바뀌는 때를 적었다. 끄기 동작은 2배속이다.</p>'
                     '<div class="clips">' + "".join(_video(c, c.get("caption") or c["title"]) for c in fw) + "</div>")
        parts.append('<h3>단계 4-1 — 정책을 다시 배우기 전과 뒤</h3>'
                     '<p class="note">11-19의 마지막 정책(다시 배우기 전)과 펌웨어에 올린 정책(다시 배운 뒤)을 같은 조건으로 걸린 것이다. 위 둘은 정책이 보는 포획점을 앞으로 10 mm 틀어 준 것, 아래 둘은 걷다가 멈추라고 한 것이다.</p>'
                     '<div class="clips">' + "".join(_video(c, c.get("caption") or c["title"]) for c in pol) + "</div>")
    groups = {}
    for c in main:
        trial = bool(re.search(r"_try\d", c["name"]))
        tag = re.search(r"_s\d+_([A-Za-z0-9]+)$", c.get("run") or "")              # 변형 묶음(얼굴 벌점·H5·H3)은 꼬리표를 제목에 붙인다
        if tag and not c.get("label") and tag.group(1) in TAGS:
            c = {**c, "label": TAGS[tag.group(1)]}
        key = (c.get("cond"), c.get("foot"), trial, c.get("label") or "")
        groups.setdefault(key, []).append(c)
    for (cond, foot, trial, label), cs in groups.items():
        title = cs[0]["title"] + (" — 시험 학습(짧게 돌린 것)" if trial else "") + (f" — {label}" if label else "")
        parts.append(f'<h3>{esc(title)}</h3><div class="clips">' + "".join(_video(c, f"명령 {c['vx']:.2f} m/s" + (f", 돌기 {c['wz']:.1f} rad/s" if c.get("wz") else "")) for c in cs) + "</div>")
    if prog:
        runs = {}
        for c in prog:
            runs.setdefault(c["run"], []).append(c)
        for run, cs in runs.items():
            cs.sort(key=lambda c: c["iter"])
            lab = f' — {cs[0]["label"]}' if cs[0].get("label") else ""
            parts.append(f'<h3>학습이 진행되며 걸음이 바뀌는 모습 — {esc(cs[0]["title"] + lab)}</h3>'
                         '<p class="note">같은 정책을 학습 도중에 꺼내 같은 명령으로 걸려 본 것이다. 처음에는 서 있기만 하다가 걸음을 찾고, 그 뒤로 다듬어진다.</p>'
                         '<div class="clips small">' + "".join(_video(c, f"갱신 {c['iter']:,}번째") for c in cs) + "</div>")
    return "\n".join(parts)


def _figs_html(figdir: Path | None) -> str:
    if figdir is None or not figdir.exists():
        return '<p class="empty">그림은 평가가 끝나는 대로 올린다.</p>'
    (OUT / "img").mkdir(parents=True, exist_ok=True)
    parts = []
    for name, title, note in FIGS:
        src = figdir / name
        if not src.exists():
            continue
        shutil.copyfile(src, OUT / "img" / name)
        parts.append(f'<figure class="fig"><div class="paper"><img src="img/{name}" alt="{esc(title)}" loading="lazy"></div>'
                     f'<figcaption><b>{esc(title)}</b> {esc(note)}</figcaption></figure>')
    for name, title, note in FIGS_W3:
        src = ROOT / "docs" / "reports" / "walk_w3" / name
        if not src.exists():
            continue
        shutil.copyfile(src, OUT / "img" / f"w3_{name}")
        parts.append(f'<figure class="fig"><div class="paper"><img src="img/w3_{name}" alt="{esc(title)}" loading="lazy"></div>'
                     f'<figcaption><b>{esc(title)}</b> {esc(note)}</figcaption></figure>')
    return "\n".join(parts) or '<p class="empty">그림은 평가가 끝나는 대로 올린다.</p>'


def _table_html(S: dict | None) -> str:
    if not S or not S.get("groups"):
        return '<p class="empty">표는 평가가 끝나는 대로 올린다.</p>'
    head = "<tr><th>조건</th><th>명령 m/s</th><th>넘어짐</th>" + "".join(f"<th>{esc(n)}</th>" for _k, n, _s, _d in TABLE_KEYS) + "</tr>"
    body = []
    order = {"B0": 0, "B1": 1, "B2": 2, "B3": 3, "B4": 4, "B5": 5}
    for g, e in sorted(S["groups"].items(), key=lambda kv: (order.get(kv[1]["cond"], 9), kv[1]["foot"], kv[0])):
        if e["cond"] == "B0" and not g.endswith("sysid"):
            continue
        speeds = [v for v in (TABLE_SPEEDS if e["cond"] != "B0" else sorted(e["by_speed"])) if v in e["by_speed"]]
        for i, v in enumerate(speeds):
            a = e["by_speed"][v]
            cells = []
            for k, _n, sc, dg in TABLE_KEYS:
                cells.append(f"<td>{a[k][0] * sc:.{dg}f}</td>" if k in a else "<td>–</td>")
            first = f'<th rowspan="{len(speeds)}" class="grp"><span class="dot {COND_COLOR.get(e["cond"], "base")}"></span>{esc(_group_label(g, e))}<small>씨앗 {a["n"]}개</small></th>' if i == 0 else ""
            bad = ' class="bad"' if a["fell"] else ""
            body.append(f'<tr{" class=\"first\"" if i == 0 else ""}>{first}<td>{float(v):.2f}</td><td{bad}>{a["fell"]}/{a["n"]}</td>{"".join(cells)}</tr>')
    return f'<div class="scroll"><table class="data"><thead>{head}</thead><tbody>{"".join(body)}</tbody></table></div>'


def _md_table_html(md: str) -> str:
    """w2_report가 낸 md 표(또는 '결과 없음' 한 줄) → HTML. 첫 칸은 왼쪽, 나머지는 숫자 칸."""
    lines = [l for l in md.splitlines() if l.startswith("|")]
    if len(lines) < 3:
        return f'<p class="empty">{esc(md.strip())}</p>'
    cells = lambda l: [c.strip() for c in l.strip().strip("|").split("|")]
    head = "".join(f"<th>{esc(c)}</th>" for c in cells(lines[0]))
    body = "".join("<tr>" + "".join((f'<th class="grp">{esc(c)}</th>' if i == 0 else f"<td>{esc(c)}</td>") for i, c in enumerate(cells(l))) + "</tr>" for l in lines[2:])
    return f'<div class="scroll"><table class="data wide"><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def _wide_html(S: dict | None) -> str:
    """넓힌 평가(무작위 실행·밀림 회복·방향 전환·요철 바닥·정지턱·폰 하중) — 보고서 표(sim.walk.w2_report)를 그대로 옮긴다. 아직 없는 평가는 한 줄 글."""
    if not S or not S.get("groups"):
        return '<p class="empty">넓힌 평가는 정책이 모이는 대로 올린다.</p>'
    from sim.walk import w2_report as R
    n = next(iter((S.get("robust") or {}).values()), {}).get("n")
    blocks = [
        (f"무작위 실행 — 조건마다 {n}회" if n else "무작위 실행", "한 번에 18초: 6초마다 명령 속도를 바꾸고(0.10~0.45 m/s 가운데 하나, 다섯 구간에 한 번꼴로 돌기), 걷는 중 한 번 아무 쪽에서 민다(0~1.0 N·s). "
         "마찰·머리 질량·무게중심·서보 세기·전압·지연을 실행마다 다르게 뽑는다. 절반의 실행에는 서보 기어의 틈(백래시)도 넣는다.", R.robust(S) + "\n\n**명령 속도 구간마다 넘어진 수 / 그 구간에 들어간 수**\n\n" + R.robust_speed(S)),
        ("밀림 회복 — 걷는 중(0.10 m/s)", "걷는 중 몸통을 0.1초 동안 밀어 넘어지지 않는 가장 큰 충격량. 걸음의 여덟 때에 밀어 가장 불리한 때(최소)와 가운데 값을 적는다. 찾는 상한은 1.6 N·s.", R.push(S, "push")),
        ("밀림 회복 — 서 있을 때", "명령 속도 0으로 서 있다가 밀렸을 때.", R.push(S, "stand")),
        ("방향 전환", "제자리와 0.15 m/s로 걸으며 돌기. 문서의 목표는 180°를 3초 안에. 시간 뒤의 괄호(1/2)는 평가 시간 안에 180°를 다 돈 씨앗 수다.", R.turn(S)),
        ("요철 바닥 ±3 mm", "50 mm 격자마다 높이가 다른 바닥에서 14초씩, 바닥 세 가지로.", R.bumps(S)),
        ("걷다가 정지턱에 닿은 것", R.STOP_NOTE, "**무작위 실행(넘어지지 않은 것)**\n\n" + R.robust_stops(S) + "\n\n**무작위화 없는 속도 스윕**\n\n" + R.stops(S)),
        ("폰이 앞으로 떨어지려는 힘", "사양서 규칙: 자석의 최소 떼는 힘 10 N이 걷기·고개 동작 시뮬 최대의 3배 이상(한도 3.33 N). 칸 = 순간 최대 / 5 ms 평균 최대. 무작위 실행의 값은 밀려 비틀거릴 때의 "
         "여유를 보는 참고 값이다. 백래시 판의 값은 기어 모형(25 Hz로 울리는 스프링)이 부풀린 것이라 판단에는 쓰지 않는다.", "**속도마다(무작위화 없음) — 학습한 걸음**\n\n" + R.phone(S) + "\n\n**속도마다(무작위화 없음) — 지금 걸음(B0)**\n\n" + R.phone(S, b0=True)
         + "\n\n**무작위 실행(넘어지지 않은 것)**\n\n" + R.robust_loads(S)),
    ]
    out = []
    for title, note, md in blocks:
        parts = []
        for chunk in md.split("\n\n"):
            c = chunk.strip()
            if not c:
                continue
            if c.startswith("**") and c.endswith("**"):
                parts.append(f'<p class="sub">{esc(c.strip("*"))}</p>')
            elif c.startswith("|"):
                parts.append(_md_table_html(c))
            else:
                parts.append(f'<p class="empty">{esc(c)}</p>')
        out.append(f'<details><summary>{esc(title)}</summary><p class="note read">{esc(note)}</p>{"".join(parts)}</details>')
    return "".join(out)


QUALITY_KO = {"self_contact_ratio": "두 다리가 닿는 시간(비율)", "toe_out_deg": "발끝 벌어짐 °", "toe_out_diff_deg": "발끝 방향 좌우 차 °", "foot_tilt_deg": "디딘 발 옆 기울기 °",
              "step_len_asym": "걸음 길이 좌우 차(비율)", "trunk_roll_mean_deg": "몸통이 옆으로 기운 각 °", "trunk_roll_amp_deg": "몸통 좌우 흔들림 폭 °",
              "trunk_pitch_mean_deg": "몸통이 앞(+)뒤(−)로 기운 각 °", "arm_amp_diff_deg": "두 팔 진폭 차 °", "arm_offset_deg": "팔 가운데 자리 치우침 °", "arm_lr_corr": "두 팔 상관",
              "arm_leg_corr": "팔과 같은 쪽 다리의 상관(−1 = 반대로)", "arm_amp_deg": "팔 진폭 °(한쪽)",
              "face_w_rms_dps": "얼굴 각속도 °/s", "phone_n": "폰 순간 하중 N", "넘어짐": "넘어짐"}


def _quality_html(sweep: Path | None) -> str:
    """걸음 모양 점검: 실행마다 한도를 넘은 항목(속도별 값). 숫자가 좋아도 모양이 어색한 걸음을 그대로 적는다."""
    if not sweep or not Path(sweep).exists():
        return ""
    from sim import walk
    from sim.walk import w2
    rows = json.loads(Path(sweep).read_text(encoding="utf-8"))["rows"]
    tp = Path(sweep).with_name(Path(sweep).name.replace("sweep", "turn"))
    turns = json.loads(tp.read_text(encoding="utf-8")) if tp.exists() and tp != Path(sweep) else None
    q = w2.quality(rows, turns)
    if not q:
        return ""
    Q = walk.cfg()["w2"]["quality"]
    body = []
    for run, bad in sorted(q.items()):
        sp = w2.spec_of(run) if (RL / run / "policy.json").exists() else {}
        label = _group_label(w2.group(run), sp) + (f" · 씨앗 {m.group(1)}" if (m := re.search(r"_s(\d+)", run)) else "")
        if not bad:
            body.append(f'<tr class="first"><th class="grp">{esc(label)}</th><td colspan="3" style="text-align:left;color:var(--ok)">한도를 넘은 것 없음</td></tr>')
            continue
        by = {}
        for vx, k, v, lim in bad:
            by.setdefault(k, []).append((vx, v, lim))
        for i, (k, vs) in enumerate(by.items()):
            name = "걸으며 돌기 추종(비율, 명령 " + k.split("@")[1] + " rad/s)" if k.startswith("yaw_track") else QUALITY_KO.get(k, k)
            lim = vs[0][2]
            vals = ", ".join(f"{vx:.2f} m/s: {'–' if v is None else v}" for vx, v, _l in vs)
            first = f'<th class="grp" rowspan="{len(by)}">{esc(label)}</th>' if i == 0 else ""
            body.append(f'<tr{" class=\"first\"" if i == 0 else ""}>{first}<td style="text-align:left;font-family:inherit">{esc(name)}</td><td>{"" if lim is None else lim}</td>'
                        f'<td class="bad" style="text-align:left">{esc(vals)}</td></tr>')
    sp_txt = ", ".join(f"{v:.2f}" for v in Q["speeds"])
    return ('<h3>걸음 모양 점검</h3><p class="note read">속도·무릎 숫자가 좋아도 모양이 어색한 걸음(절뚝, 기운 몸통, 벌어진 발끝, 따로 노는 팔, 닿는 다리)을 걸러 내려고 '
            f'정책마다 명령 {sp_txt} m/s에서 재는 값이다. 아래는 한도를 넘은 것만 적었다.</p>'
            '<div class="scroll"><table class="data"><thead><tr><th style="text-align:left">정책</th><th style="text-align:left">항목</th><th>한도</th>'
            f'<th style="text-align:left">값</th></tr></thead><tbody>{"".join(body)}</tbody></table></div>')


def _history_html(D: dict) -> str:
    parts = []
    st_ko = {"done": "끝", "running": "진행 중", "todo": "아직"}
    for st in D["stages"]:
        items = "".join(f'<li class="k-{it["kind"]}"><span class="kind">{KIND_KO[it["kind"]]}</span><div><b>{esc(it["title"])}</b><p>{esc(it["body"])}</p></div></li>' for it in st["items"])
        parts.append(f'<section class="stage"><header><span class="sid">{esc(st["id"])}</span><h3>{esc(st["name"])}</h3>'
                     f'<span class="tag {st["status"]}">{st_ko.get(st["status"], st["status"])}</span><span class="date">{esc(st["date"])}</span></header><ul class="log">{items}</ul></section>')
    return "\n".join(parts)


def build(summary: Path | None = None, figs: Path | None = None, headline: list | None = None, note: str | None = None, sweep: Path | None = None) -> Path:
    D = yaml.safe_load(DEVLOG.read_text(encoding="utf-8"))
    S = json.loads(Path(summary).read_text(encoding="utf-8")) if summary and Path(summary).exists() else None
    pr = _progress()
    clips = _clips()
    stamp = time.strftime("%Y-%m-%d %H:%M")
    running = any(s["status"] == "running" for s in D["stages"])
    status = f"학습 진행 중 · 실행 {pr['done']}/{PLANNED}개 끝" if running and pr["done"] < PLANNED else "평가·정리 중" if running else "단계 끝"
    head_items = headline if headline is not None else D.get("headline") or []
    hl = "".join(f'<div class="kv"><dt>{esc(h["label"])}</dt><dd>{esc(h["value"])}<small>{esc(h.get("note", ""))}</small></dd></div>' for h in head_items)
    conds = "".join(f'<div class="kv"><dt><span class="dot {COND_COLOR.get(k, "base")}"></span>{esc(k)}</dt><dd>{esc(v)}</dd></div>' for k, v in D["conditions"].items())
    terms = "".join(f'<div class="kv"><dt>{esc(k)}</dt><dd>{esc(v)}</dd></div>' for k, v in D["terms"].items())
    nxt = "".join(f"<li>{esc(x)}</li>" for x in D["next"])
    page = TEMPLATE
    design = re.sub(r"<!--.*?-->", "", DESIGN.read_text(encoding="utf-8"), flags=re.S).strip() if DESIGN.exists() else ""
    for key, val in (("@@DESIGN@@", design), ("@@STAMP@@", stamp), ("@@STATUS@@", esc(status)), ("@@GOAL@@", esc(D["goal"])), ("@@HEADLINE@@", hl or ""),
                     ("@@NOTE@@", f'<p class="note lead">{esc(note)}</p>' if note else ""),
                     ("@@VIDEOS@@", _videos_html(clips)), ("@@FIGS@@", _figs_html(Path(figs) if figs else None)), ("@@TABLE@@", _table_html(S) + _quality_html(sweep)), ("@@WIDE@@", _wide_html(S)),
                     ("@@HISTORY@@", _history_html(D)), ("@@CONDS@@", conds), ("@@TERMS@@", terms), ("@@NEXT@@", nxt)):
        page = page.replace(key, val)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "index.html").write_text(page, encoding="utf-8")
    files = sorted(str(p.relative_to(OUT)) for d in ("img", "vid") for p in (OUT / d).glob("*") if p.is_file() and p.suffix in (".mp4", ".jpg", ".png", ".webp"))
    (OUT / "preview.html").write_text('<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">'
                                      '<style>body{margin:0;font:14px system-ui}img{max-width:100%}</style></head><body>' + page + "</body></html>", encoding="utf-8")
    (OUT / "files.json").write_text(json.dumps(files, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[page] {OUT / 'index.html'} — 영상 {len(clips)}개, 파일 {len(files)}개, 합계 {sum((OUT / f).stat().st_size for f in files) / 1e6:.1f} MB")
    return OUT / "index.html"


TEMPLATE = r"""<title>보행 개발 보고</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500&family=IBM+Plex+Sans+KR:wght@500;600&family=Noto+Sans+KR:wght@400;500;700&display=swap">
<style>
/* 배치: 한 단 보고서. 글은 읽는 폭(44rem), 영상·그림·표는 넓은 폭(68rem). 위에서 아래로 — 지금 상태 → 걷는 모습 → 그림 → 표 → 개발 내역 → 낱말 */
:root {
  --bg: #f4f6f9; --surface: #ffffff; --ink: #131820; --sub: #465062; --mute: #778296; --line: #d9dee7; --line-soft: #e8ecf2;
  --accent: #2460c4; --accent-soft: #e4edfb; --bad: #c2362b; --bad-soft: #fbe9e7; --ok: #19794f; --ok-soft: #e2f4ec; --run: #9a6200; --run-soft: #fbf0d9;
  --b2: #2a78d6; --b3: #eb6834; --b4: #1baf7a; --b5: #eda100; --base: #8a93a3;
  --paper: #fcfcfb;
  --display: "IBM Plex Sans KR", "Noto Sans KR", "Apple SD Gothic Neo", "Malgun Gothic", sans-serif;
  --body: "Noto Sans KR", "Apple SD Gothic Neo", "Malgun Gothic", system-ui, sans-serif;
  --mono: "IBM Plex Mono", ui-monospace, "SFMono-Regular", Menlo, monospace;
}
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) {
  --bg: #0e1116; --surface: #161a21; --ink: #e7eaf0; --sub: #a9b2c2; --mute: #7d8798; --line: #2a303b; --line-soft: #1f242d;
  --accent: #86b2ff; --accent-soft: #18263d; --bad: #ff8a7d; --bad-soft: #3a1c19; --ok: #5fd3a0; --ok-soft: #12301f; --run: #f0bd5e; --run-soft: #33270f;
  --b2: #4f97ec; --b3: #f08552; --b4: #36c591; --b5: #f2b532; --base: #8a93a3; --paper: #fcfcfb; color-scheme: dark } }
:root[data-theme="dark"] {
  --bg: #0e1116; --surface: #161a21; --ink: #e7eaf0; --sub: #a9b2c2; --mute: #7d8798; --line: #2a303b; --line-soft: #1f242d;
  --accent: #86b2ff; --accent-soft: #18263d; --bad: #ff8a7d; --bad-soft: #3a1c19; --ok: #5fd3a0; --ok-soft: #12301f; --run: #f0bd5e; --run-soft: #33270f;
  --b2: #4f97ec; --b3: #f08552; --b4: #36c591; --b5: #f2b532; --base: #8a93a3; --paper: #fcfcfb; color-scheme: dark }
* { box-sizing: border-box }
body { background: var(--bg); color: var(--ink); font-family: var(--body); font-size: 15px; line-height: 1.7; padding-block: 2.2rem 4rem;
  padding-left: max(16px, env(safe-area-inset-left, 0px)); padding-right: max(16px, env(safe-area-inset-right, 0px)) }
.wrap { max-width: 68rem; margin: 0 auto; display: flex; flex-direction: column; gap: 2.6rem }
.read { max-width: 44rem }
h1, h2, h3 { font-family: var(--display); font-weight: 600; text-wrap: balance; margin: 0; letter-spacing: -0.01em }
h1 { font-size: 2rem; line-height: 1.25 }
h2 { font-size: 1.3rem; padding-bottom: .55rem; border-bottom: 1px solid var(--line) }
h3 { font-size: 1.02rem }
p { margin: 0 }
section.block { display: flex; flex-direction: column; gap: 1.1rem }
.eyebrow { font-family: var(--mono); font-size: .78rem; color: var(--mute); letter-spacing: .04em }
.top { display: flex; flex-direction: column; gap: .8rem }
.meta { display: flex; flex-wrap: wrap; gap: .5rem .9rem; align-items: center; color: var(--sub); font-size: .88rem }
.tag { display: inline-block; font-size: .76rem; font-weight: 500; padding: .08rem .55rem; border-radius: 999px; background: var(--accent-soft); color: var(--accent); white-space: nowrap }
.tag.running { background: var(--run-soft); color: var(--run) } .tag.done { background: var(--ok-soft); color: var(--ok) } .tag.bad { background: var(--bad-soft); color: var(--bad); margin-left: .4rem }
.lead { color: var(--sub); font-size: 1rem }
.kvs { display: grid; grid-template-columns: repeat(auto-fit, minmax(15rem, 1fr)); gap: 0 2rem; margin: 0 }
.kv { display: grid; grid-template-columns: 9.5rem minmax(0, 1fr); gap: .8rem; padding: .55rem 0; border-bottom: 1px solid var(--line-soft) }
.kv dt { color: var(--sub); font-size: .88rem; display: flex; align-items: baseline; gap: .45rem }
.kv dd { margin: 0; font-weight: 500 } .kv dd small { display: block; font-weight: 400; color: var(--mute); font-size: .82rem; line-height: 1.5 }
.kvs.head { grid-template-columns: repeat(auto-fit, minmax(min(100%, 12.5rem), 1fr)); gap: 1.2rem 2rem }
.kvs.head .kv { display: flex; flex-direction: column; gap: .2rem; padding: 0 0 0 .9rem; border-bottom: 0; border-left: 2px solid var(--line) }
.kvs.head .kv dd { font-family: var(--mono); font-size: 1.15rem; line-height: 1.4 } .kvs.head .kv dd small { font-family: var(--body); margin-top: .25rem }
.kvs.wide .kv { grid-template-columns: 7rem minmax(0, 1fr) } .kvs.wide .kv dd { font-weight: 400; color: var(--sub) }
.kvs.one { grid-template-columns: minmax(0, 1fr) }
.dot { display: inline-block; width: .62rem; height: .62rem; border-radius: 50%; background: var(--base); flex: none; margin-right: .1rem; translate: 0 .02rem }
.dot.b2 { background: var(--b2) } .dot.b3 { background: var(--b3) } .dot.b4 { background: var(--b4) } .dot.b5 { background: var(--b5) }
.note { color: var(--mute); font-size: .88rem }
.toc { display: flex; flex-wrap: wrap; gap: .35rem .5rem; font-size: .86rem }
.toc a { color: var(--accent); text-decoration: none; padding: .12rem .6rem; border: 1px solid var(--line); border-radius: 999px; background: var(--surface) }
.toc a:hover { border-color: var(--accent) }
a { color: var(--accent) }
.body { color: var(--sub) }
.two { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 24rem), 1fr)); gap: 1.6rem 2.4rem }
.two > div { display: flex; flex-direction: column; gap: .7rem; min-width: 0 }
ol.why { margin: 0; padding-left: 1.25rem; color: var(--sub); display: flex; flex-direction: column; gap: .35rem } ol.why b { color: var(--ink) }
ul.plainlist { margin: 0; padding-left: 1.2rem; color: var(--sub); display: flex; flex-direction: column; gap: .3rem } ul.plainlist b { color: var(--ink) }
table.plain { border-collapse: collapse; width: 100%; font-size: .88rem }
table.plain th, table.plain td { padding: .45rem .8rem; text-align: left; vertical-align: top; border-top: 1px solid var(--line-soft) }
table.plain thead th { font-weight: 500; color: var(--sub); border-top: 0; border-bottom: 1px solid var(--line); white-space: nowrap }
table.plain tbody th { font-weight: 500; white-space: nowrap } table.plain td { color: var(--sub); min-width: 9rem }
details { border-top: 1px solid var(--line); padding: .15rem 0 }
details:last-of-type { border-bottom: 1px solid var(--line) }
details > summary { cursor: pointer; padding: .6rem 0; font-family: var(--display); font-weight: 600; font-size: 1rem; list-style-position: inside }
details > summary:hover { color: var(--accent) }
details[open] { padding-bottom: 1rem } details[open] > * + * { margin-top: .8rem }
svg.cycle { width: 100%; max-width: 26rem; height: auto; display: block }
svg.cycle .t { font-family: var(--body); font-size: 9.5px; fill: var(--sub) } svg.cycle .t.c { fill: var(--accent); font-weight: 500 } svg.cycle .t.m { fill: var(--mute) }
svg.cycle .curve { stroke: var(--ink); stroke-width: 1.6 } svg.cycle .bar { fill: var(--b2); opacity: .85 } svg.cycle .bar.b { fill: var(--b3) }
svg.cycle .cap line { stroke: var(--accent); stroke-width: 1; stroke-dasharray: 3 3 }
pre.mermaid { margin: 0; overflow-x: auto; background: var(--paper); border: 1px solid var(--line); border-radius: .45rem; padding: .8rem }
.empty { color: var(--mute); padding: 1rem 1.1rem; border: 1px dashed var(--line); border-radius: .5rem }
.clips { display: grid; grid-template-columns: repeat(auto-fill, minmax(min(100%, 21rem), 1fr)); gap: 1.1rem }
.clips.small { grid-template-columns: repeat(auto-fill, minmax(min(100%, 11.5rem), 1fr)) }
.clips.small .clip .num { margin-left: 0; flex-basis: 100% }
figure { margin: 0 }
.clip { display: flex; flex-direction: column; gap: .45rem; min-width: 0 }
.clip video { width: 100%; aspect-ratio: 960 / 592; background: var(--paper); border: 1px solid var(--line); border-radius: .45rem; display: block }
.clip figcaption { display: flex; flex-wrap: wrap; align-items: baseline; gap: .15rem .5rem; font-size: .88rem }
.clip .num { font-family: var(--mono); font-size: .8rem; color: var(--mute); margin-left: auto; font-variant-numeric: tabular-nums }
.fig { display: flex; flex-direction: column; gap: .5rem }
.paper { background: var(--paper); border: 1px solid var(--line); border-radius: .45rem; padding: .4rem; overflow-x: auto }
.paper img { display: block; max-width: 100%; height: auto; margin: 0 auto }
.fig figcaption { color: var(--sub); font-size: .9rem; max-width: 44rem }
.scroll { overflow-x: auto; border: 1px solid var(--line); border-radius: .45rem; background: var(--surface) }
table.data { border-collapse: collapse; width: 100%; font-size: .84rem; font-variant-numeric: tabular-nums }
table.data th, table.data td { padding: .38rem .7rem; text-align: right; white-space: nowrap }
table.data thead th { font-weight: 500; color: var(--sub); border-bottom: 1px solid var(--line); background: var(--surface); position: sticky; top: 0 }
table.data td { font-family: var(--mono) }
table.data th.grp { text-align: left; font-weight: 500; vertical-align: top; white-space: normal; min-width: 11rem } table.data th.grp small { display: block; color: var(--mute); font-weight: 400 }
table.data.wide tbody tr > * { border-top: 1px solid var(--line-soft) } table.data.wide th.grp { min-width: 9rem; white-space: nowrap } table.data.wide thead th:first-child { text-align: left } table.data.wide thead th { white-space: normal; min-width: 4.5rem; vertical-align: bottom }
p.sub { font-weight: 600; font-size: .9rem; margin-top: 1rem }
table.data tr.first > * { border-top: 1px solid var(--line) } table.data td.bad { color: var(--bad); font-weight: 500 }
.stage { display: flex; flex-direction: column; gap: .7rem }
.stage > header { display: flex; flex-wrap: wrap; align-items: baseline; gap: .4rem .7rem }
.sid { font-family: var(--mono); font-size: .82rem; color: var(--accent); font-weight: 500 } .date { font-family: var(--mono); font-size: .78rem; color: var(--mute); margin-left: auto }
ul.log { list-style: none; margin: 0; padding: 0; display: flex; flex-direction: column }
ul.log li { display: grid; grid-template-columns: 8.2rem minmax(0, 1fr); gap: .9rem; padding: .7rem 0; border-top: 1px solid var(--line-soft) }
ul.log .kind { font-size: .78rem; color: var(--mute); padding-top: .15rem } ul.log li.k-problem .kind { color: var(--bad) } ul.log li.k-result .kind { color: var(--ok) } ul.log li.k-run .kind { color: var(--run) }
ul.log p { color: var(--sub); font-size: .92rem; margin-top: .15rem }
ol.next { margin: 0; padding-left: 1.3rem; color: var(--sub) } ol.next li { padding: .15rem 0 }
footer { color: var(--mute); font-size: .82rem; border-top: 1px solid var(--line); padding-top: 1rem }
@media (max-width: 34rem) { h1 { font-size: 1.6rem } .kv, .kvs.wide .kv { grid-template-columns: minmax(0, 1fr); gap: .1rem } ul.log li { grid-template-columns: minmax(0, 1fr); gap: .15rem } .clip .num { margin-left: 0 } }
video:focus-visible, a:focus-visible { outline: 2px solid var(--accent); outline-offset: 2px }
</style>
<div class="wrap">
  <header class="top">
    <span class="eyebrow">폰 얼굴 휴머노이드 · 보행 연구 W0–W3</span>
    <h1>보행 개발 보고</h1>
    <div class="meta"><span class="tag running">@@STATUS@@</span><span>기준 @@STAMP@@</span><span>가상(시뮬레이션)에서만 — 실물 시험 전</span></div>
    <p class="lead read">@@GOAL@@</p>
    <nav class="toc" aria-label="이 페이지의 칸"><a href="#idea">어떤 생각으로 만드나</a><a href="#now">지금까지</a><a href="#video">걷는 모습</a><a href="#figures">결과 그림</a><a href="#table">속도마다 지표</a><a href="#wide">넓힌 평가</a><a href="#history">개발 내역</a><a href="#next">남은 일</a></nav>
  </header>

  <section class="block" id="idea">
    <h2>어떤 생각으로 만드나</h2>
    @@DESIGN@@
  </section>

  <section class="block" id="now">
    <h2>지금까지</h2>
    @@NOTE@@
    <dl class="kvs head">@@HEADLINE@@</dl>
  </section>

  <section class="block" id="video">
    <h2>걷는 모습</h2>
    <p class="note read">판정 모델(설계 모델 + 정지턱 + 부품끼리 접촉)에서 정책을 돌려 찍었다. 왼쪽은 옆에서, 오른쪽은 앞에서 비스듬히 본 것이다. 영상을 누르면 재생된다.</p>
    @@VIDEOS@@
  </section>

  <section class="block" id="figures">
    <h2>결과 그림</h2>
    @@FIGS@@
  </section>

  <section class="block" id="table">
    <h2>속도마다 지표</h2>
    <p class="note read">판정 모델에서 무작위화 없이 14초씩 걸은 값의 씨앗 평균이다. L은 다리 길이 173 mm. 이동 비용 = 전기 에너지 ÷ (몸무게 × 거리).</p>
    @@TABLE@@
  </section>

  <section class="block" id="wide">
    <h2>넓힌 평가</h2>
    <p class="note read">밀기·무작위화·요철·돌기까지 넣은 평가다. 줄을 누르면 표가 열린다. 값은 씨앗 정책을 모은 것이고, 학습이 끝난 정책까지만 들어 있다.</p>
    @@WIDE@@
  </section>

  <section class="block" id="history">
    <h2>개발 내역</h2>
    @@HISTORY@@
  </section>

  <section class="block" id="words">
    <h2>조건과 낱말</h2>
    <dl class="kvs wide one read">@@CONDS@@</dl>
    <dl class="kvs wide one read">@@TERMS@@</dl>
  </section>

  <section class="block" id="next">
    <h2>남은 일</h2>
    <ol class="next read">@@NEXT@@</ol>
  </section>

  <footer>숫자와 영상은 저장소의 평가 코드가 만든 것을 그대로 옮긴다. 자세한 값은 단계 보고서(docs/reports/walk_w0.md · walk_w1.md · walk_w2.md)와 결정 기록(docs/DECISIONS.md 56번부터)에 있다.</footer>
</div>
"""


def figures(summary: Path, figs: Path) -> None:
    """중간 결과용 그림을 요약에서 다시 그린다(넓힌 평가를 따로 돌린 뒤 무작위 그림을 맞추는 데도 쓴다)."""
    from sim.walk import w2_figures
    w2_figures.SUMMARY, w2_figures.FIG = Path(summary), Path(figs)
    for name in ("knee", "swing_knee", "speed", "human", "robust", "learning"):
        try:
            getattr(w2_figures, name)()
        except Exception as e:                                   # 자료가 아직 없는 그림은 건너뛴다
            print(f"[page] 그림 {name} 건너뜀: {e!r}"[:200])


def refresh(partial: bool = True, jobs: int = 8, note: str | None = None) -> Path:
    """끝난 실행까지로 평가(속도 스윕) → 요약 → 그림 → 영상 기본 묶음 → 페이지. partial이면 중간 결과용 파일(out/walk_report 아래)에 쓰고,
    아니면 본 결과(docs/reports/walk_w2/summary.json·그림)를 그대로 쓴다(그쪽은 sim.walk.w2의 명령들로 먼저 만들어 둔다)."""
    from sim.walk import video, w2
    sweep = w2.REP / ("walk_w2_sweep_partial.json" if partial else "walk_w2_sweep.json")
    if partial:
        w2.sweep(jobs=jobs, out=sweep)
        w2.turn(jobs=jobs, out=w2.REP / "walk_w2_turn_partial.json")
        summary = OUT / "summary_partial.json"
        w2.summary("_partial", summary)
        figs = OUT / "figs"
        figures(summary, figs)
    else:
        summary, figs = ROOT / "docs" / "reports" / "walk_w2" / "summary.json", ROOT / "docs" / "reports" / "walk_w2"
    video.standard(jobs=min(jobs, 6))
    return build(summary, figs, note=note, sweep=sweep)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--summary", default=None)
    ap.add_argument("--figs", default=None)
    ap.add_argument("--note", default=None)
    ap.add_argument("--sweep", default=None)                 # 걸음 모양 점검에 쓸 스윕 결과 파일(없으면 그 칸을 뺀다)
    ap.add_argument("--refresh", default=None, choices=("partial", "final"))
    ap.add_argument("--redraw", action="store_true")          # --summary·--figs와 같이: 그 요약에서 중간 결과용 그림을 다시 그린 뒤 페이지를 만든다
    a = ap.parse_args()
    if a.refresh:
        refresh(a.refresh == "partial", note=a.note)
        return
    summary = a.summary or (ROOT / "docs" / "reports" / "walk_w2" / "summary.json")
    figs = a.figs or (ROOT / "docs" / "reports" / "walk_w2")
    if a.redraw:
        figures(Path(summary), Path(figs))
    build(summary, figs, note=a.note, sweep=a.sweep)


if __name__ == "__main__":
    main()
