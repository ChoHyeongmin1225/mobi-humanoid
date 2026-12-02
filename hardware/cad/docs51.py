"""단계 5-1 문서 만들기: 조립 설명서(단계 그림·부품과 나사 표·서보 설정 표·배선도), 1호기 BOM, 출력 목록.

원본: docs/assembly/steps.yaml(조립 단계), cad/fasteners.py(나사·부속 목록), docs/assembly/bom.yaml(값·구매처·확인 날짜),
out/reports/stage51_assembly.json(조립 검사 결과 — python -m cad.assembly51 check), out/reports/stage21_mass.json(슬라이서 질량·시간),
out/reports/stage2.json(출력 검사).

    python -m cad.docs51 renders    # docs/assembly/img/step_*.png (약 3분)
    python -m cad.docs51 wiring     # docs/assembly/img/wiring.png
    python -m cad.docs51 hub        # docs/assembly/img/hub_layout.png(만능기판 배치도 — docs/assembly/hub.yaml), force_off.png(강제 끄기 구멍)
    python -m cad.docs51 manual     # docs/assembly/README.md
    python -m cad.docs51 bom        # docs/assembly/bom.md
    python -m cad.docs51 prints     # docs/assembly/print_list.md
    python -m cad.docs51 all
"""
from __future__ import annotations

import json
import sys
from collections import Counter, OrderedDict

import numpy as np
import yaml

from cad import ROOT
from cad.params import load

DOC = ROOT / "hardware" / "assembly"
IMG = DOC / "img"
CHECK = ROOT / "out" / "reports" / "stage51_assembly.json"

PART_KO = {
    "hip_yaw_link": "요 링크", "hip_roll_link": "롤 링크", "thigh": "허벅지", "shin": "정강이", "ankle_link": "발목 묶음", "foot": "발",
    "shoulder": "어깨 브래킷", "upper_arm": "위팔", "forearm": "아래팔·손", "shoulder_shelf": "어깨 선반",
    "neck_bracket": "목 브래킷", "head_tilt_bracket": "머리 틸트 브래킷", "head_mount": "받침판", "head_rest": "아래 받침",
    "torso_front": "몸통 앞 반쪽", "torso_back": "몸통 뒤 반쪽", "torso_top": "몸통 윗덮개", "opencr": "OpenCR 1.0",
    "hip_yaw_servo": "고관절 요 서보", "hip_roll_servo": "고관절 롤 서보", "hip_pitch_servo": "고관절 피치 서보", "knee_servo": "무릎 서보",
    "ankle_pitch_servo": "발목 피치 서보", "ankle_roll_servo": "발목 롤 서보", "shoulder_pitch_servo": "어깨 피치 서보",
    "shoulder_roll_servo": "어깨 롤 서보", "elbow_servo": "팔꿈치 서보", "neck_pan_servo": "목 팬 서보", "neck_tilt_servo": "목 틸트 서보",
}
JOINT_KO = {"neck_pan": "목 팬", "neck_tilt": "목 틸트", "shoulder_pitch": "어깨 피치", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치",
            "hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치",
            "ankle_roll": "발목 롤"}
BRANCH = {1: "목", 2: "목", 3: "오른팔", 4: "오른팔", 5: "오른팔", 6: "왼팔", 7: "왼팔", 8: "왼팔", 9: "오른 골반", 10: "오른 골반", 11: "오른 골반",
          12: "오른 정강이", 13: "오른 정강이", 14: "오른 정강이", 15: "왼 골반", 16: "왼 골반", 17: "왼 골반", 18: "왼 정강이", 19: "왼 정강이", 20: "왼 정강이"}
IDS = OrderedDict([("neck_pan", 1), ("neck_tilt", 2), ("r_shoulder_pitch", 3), ("r_shoulder_roll", 4), ("r_elbow", 5),
                   ("l_shoulder_pitch", 6), ("l_shoulder_roll", 7), ("l_elbow", 8), ("r_hip_yaw", 9), ("r_hip_roll", 10), ("r_hip_pitch", 11),
                   ("r_knee", 12), ("r_ankle_pitch", 13), ("r_ankle_roll", 14), ("l_hip_yaw", 15), ("l_hip_roll", 16), ("l_hip_pitch", 17),
                   ("l_knee", 18), ("l_ankle_pitch", 19), ("l_ankle_roll", 20)])       # SPEC 3장 관절표
TOOL_KO = {"보통": "정밀 드라이버", "짧은": "짧은 드라이버", "오프셋": "ㄱ자(오프셋) 드라이버", "안 닿음": "닿지 않음"}
HI = (0.93, 0.45, 0.12, 1.0)          # 이 단계에 넣는 부품
OLD = (0.80, 0.81, 0.84, 1.0)
SERVO = (0.16, 0.16, 0.18, 1.0)
PCB = (0.15, 0.55, 0.32, 1.0)
BAT = (0.30, 0.42, 0.72, 1.0)


def ko(name: str) -> str:
    side = "왼쪽 " if name.startswith("l_") else "오른쪽 " if name.startswith("r_") else ""
    key = name[2:] if name[:2] in ("l_", "r_") else name
    return side + PART_KO.get(key, key)


def joint_ko(j: str) -> str:
    side = "왼 " if j.startswith("l_") else "오른 " if j.startswith("r_") else ""
    key = j[2:] if j[:2] in ("l_", "r_") else j
    return side + JOINT_KO.get(key, key)


def _steps(sc):
    from cad.assembly51 import load_steps
    return load_steps(sc)


def _walk(sc, with_mirror=False):
    """(하위 조립, 단계, 이 단계 뒤에 있는 부품, 움직이는 부품) — 거울(오른쪽)은 with_mirror일 때만."""
    members = {}
    for sub in _steps(sc):
        present = set()
        for st in sub["steps"]:
            new = list(st.get("add", []))
            for j in st.get("join", []):
                new += sorted(members[j])
            moving = list(st.get("move", new))
            present |= set(new)
            if with_mirror or "mirror_of" not in sub:
                yield sub, st, sorted(present), moving
        members[sub["id"]] = present


# ---------------------------------------------------------------- 단계 그림

def renders(only=None):
    from build123d import Pos
    from cad import render
    from cad.assembly51 import Scene, groove_world, link_locs
    sc = Scene()
    P = sc.P
    IMG.mkdir(parents=True, exist_ok=True)
    for sub, st, present, moving in _walk(sc):
        if only and st["id"] not in only:
            continue
        q = st.get("pose", {})
        T = link_locs(P, q)
        shift = None
        if st.get("travel"):
            if "groove" in st:
                d = groove_world(sc, st["groove"], q)
                if f"{st['groove']}_servo" in moving:
                    d = -d
            else:
                d = np.asarray(st["dir"], float)
            d = d / np.linalg.norm(d)
            shift = tuple(-(float(st["travel"]) + 6.0) * d)
        items = []
        for n in present:
            kind = sc.parts[n].kind
            if n in ("electronics_misc", "xiao"):                       # 질량 자리값·허브 소켓에 꽂는 것은 그리지 않는다
                continue
            mv = n in moving
            col = (HI if (mv and kind != "servo") else (0.55, 0.30, 0.12, 1.0) if mv else SERVO if kind == "servo"
                   else PCB if kind == "pcb" else BAT if kind == "battery" else OLD)
            items.append(render.Item(n, sc.placed(n, T, shift if mv else None), col))
        view = st.get("view", [1.0, 0.75, 0.6])
        if "mirror_of" in sub:
            view = [view[0], -view[1], view[2]]
        img, _ = render.render_view(items, tuple(view), (0, 0, 1), px=900)
        render.save_png(img, IMG / f"step_{st['id']}.png")
        print("그림", st["id"], len(items), "개")


# ---------------------------------------------------------------- 서보 설정 표

def servo_rows(P=None) -> list:
    """관절마다 서보 설정: ID, 서보, 방향(Drive Mode 0번 비트), 운전 모드, 위치 한계(서보 값), 전류 제한.
    서보 + 방향 = 혼 쪽에서 보아 반시계(STEP +z 축 오른손). 혼이 자식 링크에 붙으면 관절 + = STEP +z가 가리키는 base 방향 부호,
    몸체가 자식 링크에 붙으면 반대. 방향이 반대인 관절은 Drive Mode 0번 비트를 켠다 — 그러면 서보가 주고받는 위치 값(Goal·Present Position)도
    뒤집히므로(ROBOTIS e-manual: 'Goal Position, Present Position will also have inverted directions') 위치 한계와 펌웨어의 변환은 모든 관절이
    같은 식(값 = 2048 + 관절 각 ÷ 단위)이다. 단계 4-1에서 고침: 전에는 반대 비트를 켜라고 하면서 한계도 2048을 기준으로 뒤집어 적었다
    (그대로 설정하면 뒤집힌 관절은 쓸 수 있는 범위가 반대쪽이 된다). raw_min·raw_max = 반대 비트를 켜지 않은 서보라면의 값(참고)."""
    from cad.assemblies import robot
    from cad.fasteners import servo_kind
    P = P or load()
    M = robot.all_mounts(P)
    links = robot.links(P)
    unit = float(P.actuators.pulse_deg)
    from cad.fasteners import inventory
    with_idler = {x.into.split(" ")[0] for x in inventory(P) if x.kind == "disc" and x.into.endswith(" idler")}
    rows = []
    for j, sid in IDS.items():
        sv = M[j]
        L = next(L for L in links.values() if L.joint == j)
        s, ax = sv.base_axis("z")
        horn_on_child = (sv.horn_link == L.name)
        direction = s if horn_on_child else -s
        lo, hi = P.joint_ranges[j]
        a, b = 2048 + lo / unit, 2048 + hi / unit                 # 반대 비트를 켠 서보는 값이 뒤집혀 있다 — 모든 관절이 같은 식
        ra, rb = sorted((2048 + direction * lo / unit, 2048 + direction * hi / unit))
        kind = servo_kind(P, j)
        model = {"XL430": "XL430-W250-T", "XC430": "XC430-W240-T", "XM430": "XM430-W350-T"}[kind]
        mode = 5 if kind == "XM430" else 3
        cur = ""
        if kind == "XM430":
            cl = P.actuation.hip_roll_current_limit
            cur = f"{int(cl.register)} (≈ {cl.torque_nm:g} N·m)"
        rows.append({"id": sid, "joint": j, "ko": joint_ko(j), "model": model, "branch": BRANCH[sid], "reverse": direction < 0,
                     "mode": mode, "min": int(round(a)), "max": int(round(b)), "raw_min": int(round(ra)), "raw_max": int(round(rb)),
                     "range": (lo, hi), "current": cur, "idler": j in with_idler})
    return rows


# ---------------------------------------------------------------- 설명서

def _screw_table(P, st, inv, chk) -> list:
    """이 단계 나사: 규격별 개수와 공구."""
    rows = Counter()
    tool = {}
    for key in st.get("screws", []):
        key = " <- ".join(t.strip() for t in key.split("<-"))
        for s in inv.get(key, []):
            rows[s.spec] += 1
    for r in chk.get(st["id"], {}).get("screws", []):
        t = r["class"]
        tool[r["spec"]] = t if tool.get(r["spec"], "보통") == "보통" else tool[r["spec"]]
    return [(spec, n, TOOL_KO.get(tool.get(spec, "보통"), "정밀 드라이버")) for spec, n in rows.items()]


def tokens(P) -> dict:
    """문서 원본(manual_head·bom.yaml 등)의 @@토큰@@에 넣을 값 — 케이블 길이·보드 치수처럼 params에서 나오는 숫자는 손으로 적지 않는다."""
    from cad.cables import cut_length, lengths
    rows = lengths(P)
    b = float(P.cables.bundled_mm)
    long_ = {}
    for r in rows:
        L = cut_length(P, r)
        if L > b:
            n = 1 if r["branch"] == "neck" else 2                  # 팔·다리 가지는 좌우
            long_[L] = long_.get(L, 0) + n
    slack = sum(max(b, cut_length(P, r)) - cut_length(P, r) for r in rows if r["branch"] in ("l_hip", "l_shin"))
    hb = P.torso_parts.hub_board
    return {"@@LONG_CABLES@@": ", ".join(f"{L:.0f} × {n}" for L, n in sorted(long_.items())),
            "@@LEG_SLACK@@": f"{slack:.0f}",
            "@@HUB_N@@": f"{int(hb.n[0])} × {int(hb.n[1])}",
            "@@HUB_SIZE@@": f"{hb.n[0] * hb.grid:.1f} × {hb.n[1] * hb.grid:.1f}"}


def fill(text: str, tok: dict) -> str:
    for k, v in tok.items():
        text = text.replace(k, v)
    return text


def check_line(C: dict) -> str:
    """조립 검사 요약 한 줄 — 설명서 머리말과 보고서가 같은 숫자를 쓰게 검사 결과에서 만든다."""
    tc = C.get("tool_classes", {})
    n = sum(tc.values())
    jam = sum(len(r.get("slide", [])) for r in C.get("steps", []))
    miss = tc.get("안 닿음", 0)
    names = {"보통": "정밀 드라이버", "짧은": "짧은 드라이버", "오프셋": "ㄱ자 오프셋 드라이버", "안 닿음": "안 닿음"}
    parts = ", ".join(f"{names.get(k, k)} {v}개" for k, v in tc.items())
    extra = "" if not C.get("problems") else f" — **남은 문제 {len(C['problems'])}건**"
    return f"조립 순서대로 넣을 때 **걸리는 곳 {jam}**, **공구가 닿지 않는 나사 {miss}**(나사 {n}개 중 {parts}){extra}."


def manual():
    from cad.assembly51 import Scene, _screw_key
    from cad.fasteners import inventory
    sc = Scene()
    P = sc.P
    inv = {}
    for s in inventory(P):
        inv.setdefault(_screw_key(s), []).append(s)
    chk = {}
    if CHECK.exists():
        C = json.loads(CHECK.read_text(encoding="utf-8"))
        chk = {r["id"]: r for r in C["steps"]}
    else:
        C = {"problems": ["조립 검사 결과 없음"], "tool_classes": {}}
    head = fill((DOC / "manual_head.md").read_text(encoding="utf-8").replace("@@CHECK_LINE@@", check_line(C)), tokens(P))
    tail = (DOC / "manual_tail.md").read_text(encoding="utf-8")
    mass_json = ROOT / "out" / "reports" / "stage21_mass.json"          # 질량 숫자는 슬라이서 요약에서(손으로 적지 않는다)
    if mass_json.exists():
        M = json.loads(mass_json.read_text(encoding="utf-8"))
        tail = tail.replace("@@NON_SERVO@@", f"{M['non_servo_g']:,.1f}").replace("@@NS_LIMIT@@", f"{M['non_servo_limit_g']:,.0f}")
    out = [head.rstrip(), ""]
    # 서보 설정 표
    out += ["## 2. 서보 설정 표", "",
            "조립하기 전에 서보 20개(여분 2개 포함 22개)를 하나씩 OpenCR(또는 U2D2)에 연결해 아래 값으로 설정하고, 몸체에 ID를 적어 둔다. "
            "공장 값은 ID 1 · 57,600 bps(e-manual). 공통: Baud Rate(8) = 4(2 Mbps), Return Delay Time(9) = 10, Temperature Limit(31) = 72, "
            "PWM Limit(36) = 885, Position D/I/P Gain = 4000/0/640(SPEC 3장). 혼은 위치 2048에서 혼 표시와 케이스 표시가 맞은 상태로 조립한다.", "",
            "| ID | 관절 | 서보 | 버스 가지 | Drive Mode(10) 0번 비트 | Operating Mode(11) | Min/Max Position Limit(52/48) | Current Limit(38) | 아이들러 |",
            "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in servo_rows(P):
        idl = "–" if not r["idler"] else ("HN12-I101" if r["model"].startswith("XM") else "HN11-I101")
        out.append(f"| {r['id']} | {r['ko']} `{r['joint']}` | {r['model']} | {r['branch']} | {'1(반대)' if r['reverse'] else '0(정방향)'} | "
                   f"{r['mode']}{'(전류 기반 위치)' if r['mode'] == 5 else '(위치)'} | {r['min']} ~ {r['max']} ({r['range'][0]:g}° ~ {r['range'][1]:g}°) | {r['current'] or '–'} | {idl} |")
    out += ["", "- 위치 한계는 관절 범위(params `joint_ranges`)를 서보 값으로 옮긴 것(0.088°/값, 2048 = 0°). 조립 뒤 남는 영점 오차는 Homing Offset(20)으로 맞춘다.",
            "- Drive Mode 0번 비트를 1(반대)로 둔 서보는 주고받는 위치 값도 뒤집힌다(ROBOTIS e-manual). 그래서 위치 한계는 모든 관절이 같은 식(2048 + 관절 각 ÷ 0.088°)이고, "
            "값이 커지는 쪽이 늘 관절 + 방향이다. **Drive Mode를 먼저 쓰고 위치 한계를 쓴다** — 설정은 `python -m bench.servo_config`가 한다(단계 4-1).",
            "- XM430(고관절 롤)만 Operating Mode 5 — 전류 제한은 이 모드에서만 듣는다(SPEC 8장 공통).",
            "- Drive Mode 방향은 CAD의 서보 놓는 방향에서 계산한 값이다(서보 + = 혼 쪽에서 보아 반시계). 첫 전원 때 관절마다 +5° 명령으로 방향을 확인한다(실물 확인 항목).", ""]
    # 단계
    out += ["## 3. 조립 순서", "",
            "그림에서 주황색이 그 단계에 넣는 부품이다(넣는 방향 반대로 빼 놓은 모습). 왼쪽(_L)만 그렸고 오른쪽은 거울로 같다. "
            "나사 표의 '공구'는 조립 검사(나사 머리 쪽 곧은 길 길이)에서 나온 것이다.", ""]
    seen = set()
    for sub, st, present, moving in _walk(sc):
        if sub["id"] not in seen:
            seen.add(sub["id"])
            mir = " — 오른쪽도 같은 순서(거울)" if sub["id"].endswith("_L") else ""
            out += [f"### {sub['title']}{mir}", ""]
        out += [f"**{st['id']}.** {st['text']}", ""]
        if (IMG / f"step_{st['id']}.png").exists():
            out += [f"![{st['id']}](img/step_{st['id']}.png)", ""]
        rows = _screw_table(P, st, inv, chk)
        extra = st.get("parts", {})
        if rows or extra:
            out += ["| 나사·부속 | 수량 | 공구 |", "| --- | --- | --- |"]
            for spec, n, tool in rows:
                out.append(f"| {spec} | {n} | {tool} |")
            for name, n in extra.items():
                out.append(f"| {name} | {n} | – |")
            out.append("")
    out += _wiring_section(P)
    out += [tail.rstrip(), ""]
    import re
    text = re.sub(r"(?<=[ (·|/~→])-(?=\d)", "−", "\n".join(out))      # 음수 부호를 −로(코드·경로·날짜는 그대로)
    (DOC / "README.md").write_text(text, encoding="utf-8")
    print("hardware/assembly/README.md", len(out), "줄")


def _wiring_section(P) -> list:
    from cad.cables import cut_length, lengths
    out = ["## 4. 배선", "",
           "전원은 **배터리 → 퓨즈 15 A → 스위치 모듈(Pololu #2813) → 전원 허브(만능기판)와 OpenCR**로 흐른다(SPEC v1.17 — 주문 기판 없음). "
           "허브와 스위치 모듈 배선은 조립하기 전에 책상에서 만들어 테스터로 확인해 둔다(4-2·4-3장).", "",
           "### 4-1. 한눈에", "", "![배선도](img/wiring.png)", "",
           "| 어디서 | 어디로 | 선 | 메모 |", "| --- | --- | --- | --- |",
           "| 배터리 팩 +(인라인 퓨즈 15 A) · − | XT30 암(팩) ↔ XT30 수(허브에서 나온 선) | 16 AWG | 배터리 칸 위쪽에서 맞물린다 — 윗덮개만 열면 뽑을 수 있다(마지막 수단). XT30은 거꾸로 꽂히지 않는다 |",
           "| XT30 수 + | MR30 핀 1 → 스위치 모듈 VIN | 16 AWG(W3, 허브에는 잇지 않는다) | 스위치 앞 배터리 전압 |",
           "| 스위치 모듈 VOUT | MR30 핀 2 → 허브 VDD 버스선 → 서보 포트 7개의 VDD | 16 AWG(W1) | 서보 전원은 OpenCR을 거치지 않는다(SPEC 7장). 만능기판 동박으로는 전류를 보내지 않는다 |",
           "| 스위치 모듈 VOUT · GND | OpenCR 전원 입력 플러그 | 20 AWG | 서보 전원과 함께 켜지고 꺼진다 |",
           "| 허브 GND 버스선 | XT30 수 −(W2) · MR30 핀 3 → 스위치 모듈 GND(W4) | 16 AWG · 20 AWG | 서보 전류의 돌아오는 길은 W2 |",
           "| 충전 모듈 BAT+ · BAT− | 스위치 모듈 VIN · GND(작은 구멍) | 20 AWG | 퓨즈 뒤·스위치 앞. 전원을 끈 채 충전된다. 모듈은 잇기 전에 3셀로 맞춘다 |",
           "| 허브 DATA · GND | OpenCR TTL 포트 1개 | 동봉 케이블 1개를 잘라(W5, VDD 선은 잇지 않는다) | 데이터선은 7가지 모두 한 버스 |",
           "| 주 전원 버튼(택트 스위치) | 신호 6핀 1번 GND · 2번 BTN | 28 AWG 2가닥 | 허브에서 다이오드 2개로 나뉜다: D1 → 모듈 A(켜기), D2 → OpenCR(감지) |",
           "| 스위치 모듈 A · OFF | 신호 6핀 3번 A · 4번 OFF | 28 AWG | A는 켜기 전용 입력, OFF는 High(1 V 넘게)면 꺼짐. OFF는 허브에서 10 kΩ으로 GND에 |",
           "| OpenCR GPIO 출력(끄기) · 입력(버튼 감지) | 신호 6핀 5번 OFF · 6번 SENSE | 28 AWG | 핀 번호는 `firmware/config.yaml` pins의 제안 값(" + _fw_pins() + " — 아두이노 핀 번호, 배선할 때 확인). 입력은 내부 풀업 |",
           "| OpenCR UART2 · 5 V · GND | 허브 P2(TX · 5 V · GND · RX) → XIAO ESP32S3 | 4가닥 | 1 Mbps. 5 V는 허브의 쇼트키 다이오드 D3을 거쳐 XIAO 5 V 핀으로(Seeed 위키) |",
           "| 폰 감지 스위치(받침판) | OpenCR GPIO 입력 | 28 AWG 2가닥, 목 케이블과 같이 | 틸트·팬 축을 지날 때 여유 고리 |",
           ""]
    out += _hub_section(P)
    out += _switch_section(P)
    out += ["### 4-4. 서보 케이블 길이", "",
            "왼쪽·가운데 가지(오른쪽은 같은 길이). 길이 = 영점 자세 경로 × 1.1 + 관절이 돌 때 감기는 길이 + 관절마다 10 mm(`python -m cad.cables`). "
            "모두 이 길이로 잘라 만든다(동봉 180 mm 케이블의 한쪽 끝을 자르고 JST EH 접점을 다시 물림. 180 mm보다 긴 것은 새로 만든다). "
            "허브 포트는 왼쪽으로 치우쳐 있어 좌우 가운데 먼 쪽에 맞춘 길이다.", "",
            "| 가지 | 구간 | 지나는 관절 | 필요 길이 mm | 자르는 길이 mm | 만드는 법 |", "| --- | --- | --- | --- | --- | --- |"]
    ko_b = {"neck": "목", "l_arm": "팔", "l_hip": "골반", "l_shin": "정강이"}
    for r in lengths(P):
        L = cut_length(P, r)
        how = "동봉 180 mm를 잘라서" if L <= float(P.cables.bundled_mm) else "새로 만들기(22 AWG 3가닥)"
        js = " · ".join(joint_ko(j) for j in r["joints"]) or "–"
        out.append(f"| {ko_b[r['branch']]} | {r['name']} | {js} | {r['need']:.0f} | {L:.0f} | {how} |")
    out += ["", "- 관절은 서보 아이들러의 속 빈 축으로 지난다(1장 '미리 해 둘 일' 2). 고관절 요·목 팬은 몸통 바닥·윗덮개의 케이블 구멍(Ø10), 어깨 피치는 몸통 옆벽 구멍(Ø22)으로 지난다.",
            "- 케이블은 아이들러 쪽 링크를 달기 전에 서보에 꽂는다 — 링크를 달면 커넥터 덮개가 가려진다(3장 단계마다 적었다). 축으로 나온 케이블은 링크를 끼울 때 아이들러 판의 틈(폭 2.4 mm)으로 지나간다.",
            "- 링크 사이(61~72 mm)는 여유 고리만 두고 묶지 않는다. 몸통 안에서는 케이블끼리 타이로 묶는다.",
            "- 몸통 안 순서: 서보 케이블을 허브 포트에 꽂고 → 뒤 반쪽을 50 mm쯤 뒤에 둔 채 MR30 · 신호 6핀 · UART 4핀 · TTL을 잇고 → 뒤 반쪽을 닫는다(T12).", ""]
    out += _firmware_section(P)
    return out


# ---------------------------------------------------------------- 전원 허브(만능기판) — docs/assembly/hub.yaml

HUB = DOC / "hub.yaml"
NET_COL = {"VDD": "#c2410c", "GND": "#1f2328", "DATA": "#1d4ed8", "BTN": "#7c3aed", "A": "#0f766e", "OFF": "#b91c1c", "SENSE": "#a16207",
           "5V": "#be185d", "5V_X": "#db2777", "TX": "#2563eb", "RX": "#0891b2"}
NET_KO = {"VDD": "VDD(스위치 뒤 배터리 전압)", "GND": "GND", "DATA": "DATA(서보 버스)", "BTN": "BTN(주 버튼)", "A": "A(모듈 켜기 입력)",
          "OFF": "OFF(모듈 끄기 입력)", "SENSE": "SENSE(OpenCR 버튼 감지)", "5V": "5 V(OpenCR에서)", "5V_X": "5 V(다이오드 뒤, XIAO)",
          "TX": "TX(OpenCR → XIAO)", "RX": "RX(XIAO → OpenCR)"}


def hub_data() -> dict:
    return yaml.safe_load(HUB.read_text(encoding="utf-8"))


def _path_holes(path) -> list:
    """꺾은선 [[열, 행], …]이 지나는 구멍 전부(가로·세로 구간만)."""
    out = []
    for (c0, r0), (c1, r1) in zip(path, path[1:]):
        if c0 != c1 and r0 != r1:
            raise ValueError(f"비스듬한 구간 {path}")
        n = max(abs(c1 - c0), abs(r1 - r0))
        for k in range(n + 1):
            h = (c0 + ((c1 - c0) * k // n if n else 0), r0 + ((r1 - r0) * k // n if n else 0))
            if not out or out[-1] != h:
                out.append(h)
    return out


def hub_pins(H) -> dict:
    """구멍 (열, 행) → (부품 id, 다리 이름, 넷 또는 None). 한 구멍을 두 다리가 쓰면 ValueError."""
    rows = H["rows"]
    pins = {}

    def put(h, v):
        h = tuple(h)
        if h in pins:
            raise ValueError(f"구멍 {h}를 {pins[h][0]}와 {v[0]}가 같이 씀")
        pins[h] = v
    for pt in H["ports"]:
        for net in ("DATA", "VDD", "GND"):
            put((pt["col"], rows[net]), (pt["id"], net, net))
    for part in H["parts"]:
        if not (len(part["holes"]) == len(part["pins"]) == len(part["nets"])):
            raise ValueError(f"{part['id']}: holes·pins·nets 개수가 다름")
        for h, name, net in zip(part["holes"], part["pins"], part["nets"]):
            put(h, (part["id"], str(name), net))
    return pins


def hub_mounts(P) -> set:
    nc, nr = (int(v) for v in P.torso_parts.hub_board.n)
    return {(1, 1), (nc, 1), (1, nr), (nc, nr)}


def hub_check(P=None, H=None) -> list:
    """만능기판 배치(hub.yaml) 검사: 구멍 겹침, 다른 넷의 선이 같은 구멍에서 닿는지, 넷마다 모든 다리가 이어졌는지, 고정·타이 구멍을 건드리지 않는지,
    params(hub_board의 구멍 수·포트 열·포트 행·XIAO 자리)와 같은지. 문제 목록(비면 통과)."""
    P = P or load()
    H = H or hub_data()
    hb = P.torso_parts.hub_board
    nc, nr = int(hb.n[0]), int(hb.n[1])
    bad = []
    try:
        pins = hub_pins(H)
    except ValueError as e:
        return [str(e)]
    mounts, ties = hub_mounts(P), {tuple(t) for t in H["ties"]}
    for h in list(pins) + sorted(ties):
        if not (1 <= h[0] <= nc and 1 <= h[1] <= nr):
            bad.append(f"기판 밖 구멍 {h}")
    for h in sorted(mounts | ties):
        if h in pins:
            bad.append(f"고정·타이 구멍 {h}에 부품 다리 {pins[h][0]}")
    if mounts & ties:
        bad.append(f"고정 구멍과 타이 구멍이 겹침 {sorted(mounts & ties)}")
    if {k: int(v) for k, v in H["rows"].items()} != {k: int(v) for k, v in hb.port_rows.items()}:
        bad.append("포트 행이 params hub_board.port_rows와 다름")
    if sorted(pt["col"] for pt in H["ports"]) != sorted(int(v) for v in hb.ports.values()):
        bad.append("포트 열이 params hub_board.ports와 다름")
    if list(H["xiao"]["center"]) != [int(v) for v in hb.xiao_center]:
        bad.append("XIAO 자리가 params hub_board.xiao_center와 다름")
    parent, cover = {}, {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    paths = [(w["net"], w["path"]) for w in H["bus"]] + [(w["net"], w["path"]) for w in H["wires"]]
    for net, path in paths:
        try:
            hs = _path_holes(path)
        except ValueError as e:
            bad.append(str(e))
            continue
        for h in hs:
            if h in mounts or h in ties:
                bad.append(f"{net} 선이 고정·타이 구멍 {h}를 지남")
            if cover.get(h, net) != net:
                bad.append(f"구멍 {h}에서 {cover[h]} 선과 {net} 선이 닿음")
            cover[h] = net
            if h in pins and pins[h][2] != net:
                bad.append(f"{net} 선이 {pins[h][0]} {pins[h][1]} 다리(넷 {pins[h][2]}) 구멍 {h}를 지남")
        for a_, b_ in zip(hs, hs[1:]):
            parent[find(a_)] = find(b_)
    for h, (pid, name, net) in pins.items():
        if net is not None and h not in cover:
            bad.append(f"{pid} {name}({net}) 구멍 {h}에 선이 없음")
    for net in sorted({n for n, _ in paths}):
        roots = {find(h) for h, n2 in cover.items() if n2 == net}
        if len(roots) > 1:
            bad.append(f"넷 {net}이 {len(roots)}덩어리로 나뉨")
    for ld in H["leads"]:
        nets = str(ld["net"]).split("·")
        for key, net in zip(("at", "at2"), nets):
            if ld.get(key) is None:
                continue
            if cover.get(tuple(ld[key])) != net:
                bad.append(f"나가는 선 {ld['id']}의 자리 {ld[key]}가 {net} 선 위가 아님")
    return bad


def _hub_part_rows(H) -> list:
    rows = []
    for pt in H["ports"]:
        r = H["rows"]
        rows.append((pt["id"], "JST B3B-EH-A(세로, 핀 1 GND가 아래)", f"[{pt['col']}, {r['DATA']}~{r['GND']}]", "3 DATA · 2 VDD · 1 GND(위에서 아래로)", pt["to"]))
    for part in H["parts"]:
        hs = part["holes"]
        span = f"[{hs[0][0]}, {hs[0][1]}]" + (f" ~ [{hs[-1][0]}, {hs[-1][1]}]" if len(hs) > 2 else f" · [{hs[-1][0]}, {hs[-1][1]}]")
        rows.append((part["id"], part["name"], span, " · ".join(str(x) for x in part["pins"]), ""))
    return rows


def _hub_section(P) -> list:
    H = hub_data()
    hb = P.torso_parts.hub_board
    bad = hub_check(P, H)
    g = float(hb.grid)
    out = ["### 4-2. 전원 허브(만능기판) 만들기", "",
           f"2.54 mm 만능기판(구멍마다 동박이 따로인 것, 구멍 Ø1.0 이상 — BOM의 Vector 8029는 Ø1.07)을 **{int(hb.n[0])} × {int(hb.n[1])} 구멍({hb.n[0] * g:.1f} × {hb.n[1] * g:.1f} mm)**으로 잘라 스루홀 부품만 손으로 납땜한다. "
           "주문 기판은 쓰지 않는다. 구멍 자리는 [열, 행] — **부품 면을 보고**(뒤에서, 로봇에 단 방향) 왼쪽 위가 [1, 1], 열은 오른쪽으로, 행은 아래로 는다. "
           "납땜 면은 기판을 좌우로 뒤집어 보므로 열 번호가 오른쪽에서 왼쪽으로 는다(그림 아래쪽).", "",
           "![만능기판 배치도](img/hub_layout.png)", ""]
    if bad:
        out += ["**배치 검사에서 남은 문제:** " + "; ".join(bad), ""]
    out += ["**극성(JST EH 3핀, DYNAMIXEL TTL):** 핀 1 GND · 핀 2 VDD · 핀 3 DATA. 포트 7개 모두 핀 1(GND)이 아래 행이다 — "
            f"DATA {H['rows']['DATA']}행, VDD {H['rows']['VDD']}행, GND {H['rows']['GND']}행으로 가로 한 줄씩. "
            "헤더의 걸쇠 벽 방향을 7개 모두 같게 꽂고, 기판에 유성펜으로 G · V · D를 적어 둔다. "
            "JST EH는 2.5 mm 간격이라 3핀 길이가 5.00 mm(만능기판 5.08 mm) — 바깥 핀이 0.04 mm씩 안쪽이라 Ø1.0 구멍에 그대로 들어간다(핀 0.64 mm 각, 공식 권장 구멍 Ø0.9).", "",
            "| 부품 | 무엇 | 구멍 [열, 행] | 다리(구멍 순서대로) | 어디로 |", "| --- | --- | --- | --- | --- |"]
    for r in _hub_part_rows(H):
        out.append("| " + " | ".join(r) + " |")
    out += ["", f"고정 구멍: 네 귀 {', '.join(str(list(h)) for h in sorted(hub_mounts(P)))} — Ø2.2로 넓힌다. 타이 구멍: "
            f"{', '.join(str(t) for t in H['ties'])} — Ø2.0으로 넓힌다. XIAO는 소켓 두 줄 위에 꽂는다(USB-C가 왼쪽, 가운데 {H['xiao']['center']}).", "",
            "**납땜 면의 선**(만능기판 동박으로는 전류를 보내지 않는다 — VDD·GND는 16 AWG 버스선을 핀 옆에 붙여 핀마다 납땜):", "",
            "| 넷 | 선 | 지나는 구멍 [열, 행] | 길이 mm | 메모 |", "| --- | --- | --- | --- | --- |"]
    for w in H["bus"]:
        n = len(_path_holes(w["path"])) - 1
        out.append(f"| {NET_KO.get(w['net'], w['net'])} | {w['awg']} AWG 주석 도금 단선(버스선) | {' → '.join(str(q) for q in w['path'])} | {n * g:.0f} | {w['note']} |")
    for w in H["wires"]:
        n = len(_path_holes(w["path"])) - 1
        out.append(f"| {NET_KO.get(w['net'], w['net'])} | 가는 선(0.3 mm 주석선 · 넘는 곳은 30 AWG 피복선) | {' → '.join(str(q) for q in w['path'])} | {n * g:.0f} | {w['note']} |")
    out += ["", "**기판 밖으로 나가는 선:**", "", "| 선 | 넷 | 굵기 | 납땜 자리 | 길이 mm | 색 | 어디로 |", "| --- | --- | --- | --- | --- | --- | --- |"]
    for ld in H["leads"]:
        at = "기판에 잇지 않음" if ld["at"] is None else str(ld["at"]) + (f" · {ld['at2']}" if ld.get("at2") else "")
        awg = f"{ld['awg']} AWG" if isinstance(ld["awg"], int) else str(ld["awg"])
        out.append(f"| {ld['id']} | {ld['net']} | {awg} | {at} | {ld['len']} | {ld['color']} | {ld['to']} |")
    out += ["", "**납땜 순서:**", ""]
    out += [f"{i}. {t}" for i, t in enumerate(H["solder_order"], 1)]
    out += ["", "**다 만든 뒤 테스터로 확인**(전원을 잇기 전에, 하나라도 다르면 잇지 않는다):", ""]
    out += [f"{i}. {t}" for i, t in enumerate(H["checks"], 1)]
    out += ["", f"기판은 칸막이 뒷면 받침 4개에 둥근머리 M2×5로 단다(T1). 납땜 면과 칸막이 사이는 {hb.standoff:g} mm — 핀 끝과 버스선·납이 3 mm를 넘지 않게 자른다. "
            f"포트 뒤로 플러그와 케이블 굽힘 {hb.port_keepout:g} mm가 비어 있다(조립 검사의 커넥터 공간).", ""]
    return out


def _switch_section(P) -> list:
    from cad.assemblies import robot as rb
    from cad.parts import torso
    tp = P.torso_parts
    sm = tp.switch_module
    T = torso.layout(P, rb.frames(P))
    S = torso.switch_frame(P, T)
    by, bz = S["button"]
    yb = -P.servo.body[0]
    zp = torso.port_z(P, T)
    out = ["### 4-3. 스위치 모듈(Pololu #2813)과 뒤 반쪽 배선", "",
           "모듈은 몸통 뒤 반쪽 뒤벽 안쪽, OpenCR 위에 단다(B3). **부품 면(MOSFET · 기판 버튼 · LED)이 뒤벽을 보고**, 선은 반대 면(몸통 안쪽을 보는 면)에서 납땜한다. "
           f"뒤벽에서 {sm.standoff:g} mm 띄워(MOSFET 위 공기 틈 {sm.standoff - sm.comp_h:.2f} mm) 달고, 고정은 가운데 GND 큰 구멍 2개에 **나일론** M2×5(금속 나사는 머리가 옆 VIN · VOUT 납땜에 닿는다).", "",
           "달기 전에 아래 선을 납땜해 둔다. 핀 이름은 모듈 기판에 인쇄되어 있다.", "",
           "| 모듈 핀 | 선 | 어디로 | 메모 |", "| --- | --- | --- | --- |",
           "| VIN — 끝의 큰 구멍 | 16 AWG 빨강 55 mm | MR30 수 핀 1 | 5 A 넘게 흐르는 선은 큰 구멍에(Pololu 설명서) |",
           "| VOUT — 반대쪽 끝의 큰 구멍 | 16 AWG 빨강 55 mm | MR30 수 핀 2 | 허브 VDD로 |",
           "| GND — 작은 구멍 | 20 AWG 검정 55 mm | MR30 수 핀 3 | 가운데 GND 큰 구멍 2개는 고정 나사 자리라 선을 달지 않는다 |",
           "| VOUT · GND — 작은 구멍 | 20 AWG 빨강 · 검정 | OpenCR 전원 입력 플러그 | 길이는 OpenCR 전원 커넥터까지 재어 자른다 |",
           "| VIN · GND — 작은 구멍 | 20 AWG 빨강 · 검정 | 충전 모듈 BAT+ · BAT− | 스위치 앞이라 꺼진 채 충전된다 |",
           "| A | 28 AWG | 신호 6핀 3번 | 켜기 전용 입력 — 버튼이 A를 GND로 당긴다(허브 D1을 거쳐) |",
           "| OFF | 28 AWG | 신호 6핀 4번 | High(1 V 넘게)면 꺼진다 |",
           "| B · ON · CTRL | – | 잇지 않는다 | |",
           "", "뒤 반쪽 쪽 신호 6핀 커넥터(허브 P1과 맞물림): 1 GND → 주 버튼 한쪽 다리, 2 BTN → 주 버튼 다른 쪽 다리, 3 A → 모듈 A, 4 OFF → 모듈 OFF, "
           "5 OFF → OpenCR GPIO 출력, 6 SENSE → OpenCR GPIO 입력. MR30은 수가 뒤 반쪽(모듈), 암이 앞 반쪽(허브) — 핀 1 VIN · 2 VOUT · 3 GND를 두 쪽에 같이 적어 둔다.", "",
           "**강제 끄기 구멍**", "", "![강제 끄기 구멍](img/force_off.png)", "",
           f"뒤벽에 Ø{sm.force_off_hole_d:g} mm 구멍이 모듈 기판 버튼 바로 뒤에 있다 — 뒤에서 보아 주 전원 버튼에서 {'왼쪽' if by > yb else '오른쪽'}으로 {abs(by - yb):.1f} mm"
           f"{'' if abs(bz - zp) < 0.5 else f', {abs(bz - zp):.1f} mm ' + ('위' if bz > zp else '아래')}, 윗덮개 아랫면에서 {T['lid0'] - bz:.1f} mm 아래. "
           f"뒤벽 바깥 면에서 버튼 누름대까지 {S['button_depth']:.2f} mm(벽 {tp.shell:g} mm + 틈 {S['button_depth'] - tp.shell:.2f} mm). "
           "펴 놓은 클립 끝(Ø0.8~1.2 mm)을 곧게 넣어 '딸깍' 할 때까지 누른다. 누를 때마다 켜짐 · 꺼짐이 바뀐다.", "",
           "- **쓰는 때**: 보드가 멈춰 주 전원 버튼으로 꺼지지 않을 때만. 눌리는 순간 서보와 OpenCR 전원이 함께 끊긴다 — 서 있으면 그대로 무너지므로 로봇을 잡거나 눕힌 뒤에 누른다.",
           "- **마지막 수단**: 윗덮개(둥근머리 M3×6 4개)를 열고 배터리 칸 위쪽의 XT30을 뽑는다.",
           "- 꺼져 있을 때 이 구멍으로 누르면 켜진다(주 버튼과 같다). **켜져 있는지 밖에서 바로 보이는 표시는 없다** — 켤 때 서보 LED가 한 번 깜박인다(관절에는 서기 · 앉기 명령을 받은 뒤에 힘이 들어간다 — 7-4장). "
           "모듈의 초록 LED는 윗덮개를 열면 뒤벽과 모듈 사이로 보인다.",
           "- 모듈은 비상 차단 장치가 아니다(Pololu 주의 — 고장으로 전원이 끊기지 않을 수 있다). 배터리를 처음 꽂을 때는 보통 꺼진 채지만 켜져 있을 수도 있으니 LED를 본다.", ""]
    return out


def _fw_pins() -> str:
    """펌웨어 설정의 GPIO 핀 제안 값(firmware/config.yaml pins)."""
    pins = yaml.safe_load((ROOT / "software" / "firmware" / "config.yaml").read_text(encoding="utf-8"))["pins"]
    return f"끄기 {pins['power_off']} · 버튼 감지 {pins['button_sense']} · 폰 감지 스위치 {pins['phone_switch']}"


def _firmware_section(P) -> list:
    return ["### 4-5. 펌웨어 메모(단계 4-1에서 펌웨어에 넣었다 — `firmware/core/robot.cpp`)", "",
            "전원 버튼과 끄기를 다루는 펌웨어가 지켜야 할 것(SPEC v1.17 6 · 7장, Pololu #2813 제품 설명 2026-11-13 확인):", "",
            "1. **버튼 감지**: SENSE 입력(내부 풀업)이 Low면 눌림. 누르는 동안 0.5~0.6 V(다이오드 한 개)라 Low로 읽힌다.",
            "2. **켤 때 누른 것을 끄기로 세지 않는다**: 켜진 직후 2초와, 버튼을 누르고 있는 동안은 끄기 요청으로 세지 않는다. 한 번 떼어진 뒤 다시 눌린 것만 끄기 요청이다.",
            "3. **끄기 순서**: 끄기 요청 → 앉은 자세 → 뒤로 눕기(아래팔로 받친다) → 다리 펴기(무릎을 같이 또는 먼저) → 받친 두 팔을 옆으로 벌려 몸통을 내려놓기 → 토크 끔 → OFF 출력 High. 20초쯤 걸린다 — 끝날 때까지 건드리지 않는다(단계 4-3).",
            "4. **OFF 출력**: High(3.3 V, 1 V 넘으면 된다)가 끄기다 — 예전 설계(LTC2954 /KILL, Low가 끄기)와 극성이 반대. 평소에는 Low로 잡는다(부팅 때 가장 먼저 출력 Low. 핀이 떠 있는 동안은 허브의 10 kΩ과 모듈 안 20 kΩ이 내린다).",
            "5. **펄스 길이**: Pololu 설명서에 최소 길이가 없다('펄스가 꼭 필요하지는 않지만 High로 두면 다른 입력을 방해할 수 있어 펄스를 권한다'). 전원이 꺼질 때까지 High로 두고(꺼지면 핀도 내려간다), 0.5초 안에 꺼지지 않으면 Low로 내렸다가 다시 준다. 실제 걸리는 시간은 단계 5에서 잰다.",
            "6. **저전압 자동 끄기**도 같은 길로 끈다(끄기 순서 → OFF).",
            "7. CTRL · ON 핀은 쓰지 않는다. OFF가 High인 동안 버튼을 누르면 켜지지 않는다.",
            "8. 강제 끄기 구멍(모듈 기판 버튼)과 XT30 뽑기는 펌웨어가 알 수 없다 — 전원이 바로 끊긴다. 다음에 켜질 때 지난번이 정상 종료였는지 플래시에 적어 둔 표시로 본다.", "",
            "처음 켤 때 알아 둘 것(단계 4-1에서 확인):", "",
            "- **켜고 1초쯤은 로봇을 가만히 둔다.** 그동안 보드가 자이로 영점을 잰다(움직이면 기울기 추정이 어긋난다).",
            "- **일어설 때는 몸통을 잡아 준다.** 토크를 켜고 서기 자세로 가는 3초 동안은 균형 제어가 약하다.",
            "- 손으로 들어 올릴 때는 천천히 기울인다 — 86°/s보다 빠르게 젖히면 넘어짐으로 보고 목 반사가 켜진다.",
            "- 서보 설정은 `python -m bench.servo_config`, 폰 없이 명령을 보내려면 `python -m bench.phone_tool`(OpenCR USB), "
            "스케치를 올리는 순서와 첫 전원 순서는 7장, 컴파일 도구와 펌웨어 쪽 실물 확인 목록은 `software/firmware/README.md`.", ""]


def hub():
    """만능기판 배치도: 위 = 부품 면(뒤에서 본 모습), 아래 = 납땜 면(좌우로 뒤집어 본 모습)."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

    from cad import figures  # noqa: F401 — 한글 글꼴
    P = load()
    H = hub_data()
    bad = hub_check(P, H)
    if bad:
        print("hub.yaml 문제:", *bad, sep="\n  ")
    hb = P.torso_parts.hub_board
    nc, nr, g = int(hb.n[0]), int(hb.n[1]), float(hb.grid)
    pins, mounts, ties = hub_pins(H), hub_mounts(P), {tuple(t) for t in H["ties"]}
    ink, sub, board = "#1f2328", "#5b616b", "#f3ead2"
    fig, axes = plt.subplots(2, 1, figsize=(14.5, 12.6))

    def base(ax, flip, title):
        ax.set_aspect("equal")
        ax.set_xlim((nc + 2.2, -1.2) if flip else (-1.2, nc + 2.2))
        ax.set_ylim(nr + 2.4, -1.6)
        ax.axis("off")
        ax.add_patch(Rectangle((0.5, 0.5), nc, nr, fc=board, ec=ink, lw=1.2, zorder=0))
        for c in range(1, nc + 1):
            ax.text(c, 0.1, str(c), ha="center", va="bottom", fontsize=7.5, color=sub)
            for r in range(1, nr + 1):
                h = (c, r)
                if h in mounts:
                    ax.add_patch(Circle(h, 0.43, fc="white", ec=ink, lw=1.3, zorder=3))
                elif h in ties:
                    ax.add_patch(Circle(h, 0.38, fc="white", ec=sub, lw=1.0, ls="--", zorder=3))
                else:
                    ax.add_patch(Circle(h, 0.13, fc="white", ec="#b9a36a", lw=0.6, zorder=1))
        for r in range(1, nr + 1):
            lab = {int(v): k for k, v in H["rows"].items()}.get(r, "")
            ax.text(nc + 0.9 if flip else 0.1, r, f"{r}", ha="center", va="center", fontsize=7.5, color=sub)
            if lab:                                          # 포트 핀 행 이름은 행 번호 바깥쪽에(두 그림 모두 화면 왼쪽)
                ax.text(nc + 1.35 if flip else -0.35, r, lab, ha="right", va="center", fontsize=7.5, color=NET_COL[lab])
        ax.set_title(title, fontsize=11.5, color=ink, loc="left")

    # ---- 부품 면
    ax = axes[0]
    base(ax, False, f"부품 면 — 뒤에서(커넥터 쪽에서) 본 모습. 왼쪽 = 로봇 왼쪽(+y), 위 = 위. {nc} × {nr} 구멍 = {nc * g:.1f} × {nr * g:.1f} mm")
    hl, hw_ = 10.0 / 2 / g, 3.8 / 2 / g                     # JST B3B-EH-A 몸통 길이 10.0 · 폭 3.8(공식 데이터시트)
    rv = int(H["rows"]["VDD"])
    for pt in H["ports"]:
        ax.add_patch(Rectangle((pt["col"] - hw_, rv - hl), 2 * hw_, 2 * hl, fc="#ffffff", ec=ink, lw=1.0, zorder=2))
        ax.text(pt["col"], rv - hl - 0.12, pt["id"], ha="center", va="bottom", fontsize=8.5, color=ink, weight="bold")
        for net in ("DATA", "VDD", "GND"):
            ax.add_patch(Circle((pt["col"], int(H["rows"][net])), 0.2, fc=NET_COL[net], ec="none", zorder=4))
    for part in H["parts"]:
        hs = [tuple(h) for h in part["holes"]]
        cs, rs = [h[0] for h in hs], [h[1] for h in hs]
        pid = part["id"]
        if pid[0] in "XP":                                   # 핀 소켓·핀 헤더
            ax.add_patch(Rectangle((min(cs) - 0.5, min(rs) - 0.5), max(cs) - min(cs) + 1, max(rs) - min(rs) + 1,
                                   fc="#3a3f47" if pid[0] == "X" else "#22262b", ec=ink, lw=0.8, zorder=2))
            for h, name in zip(hs, part["pins"]):
                ax.add_patch(Circle(h, 0.16, fc="#d9b44a", ec="none", zorder=4))
            if max(rs) == min(rs) and pid[0] == "P":         # 가로 핀 헤더: 이름은 오른쪽 빈 자리에
                ax.text(max(cs) + 0.7, min(rs), pid + ": " + " · ".join(str(x) for x in part["pins"]) + f"({min(cs)}~{max(cs)}열)",
                        ha="left", va="center", fontsize=6.8, color=ink)
            elif max(rs) == min(rs):
                above = pid == "XS1"
                ax.text((min(cs) + max(cs)) / 2, min(rs) + (-0.62 if above else 0.62), pid + " " + " · ".join(str(x) for x in part["pins"]),
                        ha="center", va="bottom" if above else "top", fontsize=6.6, color=ink)
            else:
                ax.text(max(cs) + 0.62, (min(rs) + max(rs)) / 2, pid + "\n" + "\n".join(str(x) for x in part["pins"]), ha="left", va="center", fontsize=6.6, color=ink)
        else:                                                # 다이오드·저항(다리 두 개)
            (c0, r0), (c1, r1) = hs
            ax.plot([c0, c1], [r0, r1], color=ink, lw=1.0, zorder=3)
            mx, my = (c0 + c1) / 2, (r0 + r1) / 2
            ln = max(abs(c1 - c0), abs(r1 - r0))
            if ln > 1:
                bw = min(ln - 0.9, 1.6)
                ax.add_patch(Rectangle((mx - bw / 2, my - 0.3), bw, 0.6, fc="#e9c9a0" if pid[0] == "R" else "#f08c5a", ec=ink, lw=0.8, zorder=4))
                if pid[0] == "D":                            # 음극 띠(첫 다리 쪽)
                    kx = mx - bw / 2 + 0.12 if c0 < c1 else mx + bw / 2 - 0.3
                    ax.add_patch(Rectangle((kx, my - 0.3), 0.18, 0.6, fc=ink, ec="none", zorder=5))
            else:                                            # 세워 꽂는 다이오드: 음극 다리 쪽에 몸통
                ax.add_patch(Circle((c0, r0), 0.36, fc="#f08c5a", ec=ink, lw=0.8, zorder=4))
                ax.add_patch(Circle((c0, r0), 0.36, fc="none", ec=ink, lw=2.0, zorder=5))
            for h in hs:
                ax.add_patch(Circle(h, 0.12, fc="#d9b44a", ec="none", zorder=6))
            if pid == "D2":                                  # 위에 포트, 아래에 핀 헤더가 있어 이름은 오른쪽 끝 옆에
                ax.text(max(c0, c1) + 0.45, my, pid, ha="left", va="center", fontsize=7.5, color=ink, weight="bold")
            else:
                ax.text(mx, my + 0.75, pid, ha="center", va="center", fontsize=7.5, color=ink, weight="bold")
    xc, xr = H["xiao"]["center"]
    xw, xh = H["xiao"]["size_mm"][0] / g, H["xiao"]["size_mm"][1] / g
    ax.add_patch(Rectangle((xc - xw / 2, xr - xh / 2), xw, xh, fc="none", ec="#0f766e", lw=1.4, ls="--", zorder=7))
    ax.text(xc, xr + 1.0, "XIAO ESP32S3(소켓 위에 꽂음)", ha="center", va="center", fontsize=8, color="#0f766e")
    ax.text(xc - xw / 2 + 0.15, xr - 0.2, "USB-C", ha="left", va="center", fontsize=7.5, color="#0f766e")
    for pt in H["ports"]:
        ax.text(pt["col"], nr + 0.95, pt["to"].replace("(", "\n("), ha="center", va="top", fontsize=6.6, color=sub, rotation=0)
    ax.text(0.5, nr + 2.15, "○ 굵은 원 = 고정 구멍(Ø2.2, 둥근머리 M2×5)   ◌ 점선 원 = 타이 구멍(Ø2.0)   다이오드의 검은 띠·굵은 원 = 음극(K)",
            ha="left", va="center", fontsize=8, color=sub)

    # ---- 납땜 면
    ax = axes[1]
    base(ax, True, "납땜 면 — 기판을 좌우로 뒤집어 본 모습(열 번호가 오른쪽에서 왼쪽으로). 굵은 선 = 16 AWG 버스선, 가는 선 = 0.3 mm 주석선")
    for h, (pid, name, net) in pins.items():
        ax.add_patch(Circle(h, 0.17, fc=NET_COL.get(net, "#c8ccd2") if net else "#c8ccd2", ec="none", zorder=4))
    for w in H["bus"]:
        xs, ys = zip(*w["path"])
        ax.plot(xs, ys, color=NET_COL[w["net"]], lw=5.0, solid_capstyle="round", solid_joinstyle="round", zorder=3, alpha=0.9)
    seen = set()
    for w in H["wires"]:
        xs, ys = zip(*w["path"])
        ax.plot(xs, ys, color=NET_COL[w["net"]], lw=1.8, solid_capstyle="round", zorder=5)
        if w["net"] not in seen and w["net"] not in ("GND",):
            seen.add(w["net"])
            hs = _path_holes(w["path"])
            mx, my = hs[len(hs) // 2]
            ax.text(mx, my - 0.42, w["net"].replace("5V_X", "5V(XIAO)"), ha="center", va="bottom", fontsize=6.8, color=NET_COL[w["net"]],
                    bbox=dict(fc=board, ec="none", pad=0.2), zorder=6)
    k = 0
    for ld in H["leads"]:
        if ld["at"] is None:
            continue
        for key in ("at", "at2"):
            if ld.get(key):
                ax.add_patch(Circle(tuple(ld[key]), 0.3, fc="none", ec="#d00000", lw=1.6, zorder=7))
        c, r = ld["at"]
        awg = f"{ld['awg']} AWG" if isinstance(ld["awg"], int) else "X3P 케이블"
        if c <= 2:                                           # 왼쪽 끝(뒤집힌 그림에서는 오른쪽) 전원선: 기판 밖으로
            ax.add_patch(FancyArrowPatch((c - 0.35, r), (-0.9, r), arrowstyle="-|>", mutation_scale=9, color="#d00000", lw=1.2, zorder=7))
            ax.text(-1.0, r, f"{ld['id']} {awg} {ld['len']} mm", ha="left", va="center", fontsize=7.2, color="#d00000")
        else:
            ax.text(c, nr + 0.95 + 0.0 * k, f"{ld['id']} {awg} {ld['len']} mm — DATA {ld['at']} · GND {ld.get('at2')}", ha="center", va="top", fontsize=7.2, color="#d00000")
            k += 1
    ax.text(nc + 0.5, nr + 2.15, "붉은 원 = 기판 밖으로 나가는 선을 겹쳐 납땜하는 자리   색 점 = 부품 다리(넷 색)   VDD 버스선(4행)과 GND 버스선(5행) 사이 2.54 mm — 납이 번지지 않게",
            ha="left", va="center", fontsize=8, color=sub)
    handles = [plt.Line2D([], [], color=NET_COL[n], lw=4 if n in ("VDD", "GND") else 1.8, label=NET_KO[n]) for n in NET_COL if n in {w["net"] for w in H["bus"] + H["wires"]}]
    fig.legend(handles=handles, loc="lower center", ncol=6, frameon=False, fontsize=8)
    fig.tight_layout(rect=(0, 0.035, 1, 1))
    IMG.mkdir(parents=True, exist_ok=True)
    fig.savefig(IMG / "hub_layout.png", dpi=130)
    plt.close(fig)
    print(IMG / "hub_layout.png", "문제", len(bad))


def force_off():
    """강제 끄기 구멍 그림: 왼쪽 = 뒤에서 본 뒤벽(구멍 자리), 오른쪽 = 구멍을 지나는 단면(깊이)."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    from cad import figures  # noqa: F401 — 한글 글꼴
    from cad.assemblies import robot as rb
    from cad.parts import torso
    P = load()
    tp = P.torso_parts
    sm, c = tp.switch_module, P.torso.controller
    T = torso.layout(P, rb.frames(P))
    S = torso.switch_frame(P, T)
    by, bz = S["button"]
    yb, zp = -P.servo.body[0], torso.port_z(P, T)
    hw, z0, z1 = T["hw"], T["floor0"], T["lid0"]
    ink, sub, red = "#1f2328", "#5b616b", "#d00000"
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(13.5, 6.4), gridspec_kw={"width_ratios": [1.55, 1]})
    # 뒤에서 본 모습: 가로축 = −y(뒤에서 보면 로봇 왼쪽(+y)이 왼쪽)
    ax.set_aspect("equal")
    ax.set_xlim(hw + 8, -hw - 8)
    ax.set_ylim(z0 - 14, z1 + 12)
    ax.axis("off")
    ax.add_patch(Rectangle((-hw, z0), 2 * hw, z1 - z0, fc="#eef0f3", ec=ink, lw=1.3))
    zo = T["zb"]
    ax.add_patch(Rectangle((-c.size[0] / 2, zo), c.size[0], c.size[1], fc="none", ec=sub, lw=0.9, ls="--"))
    ax.text(0, zo + c.size[1] / 2 - 16, "OpenCR(안쪽, 점선)", ha="center", va="center", fontsize=8.5, color=sub)
    v = tp.vent
    zc = zo + c.size[1] / 2
    for k in range(int(v.n)):
        yk = (k - (v.n - 1) / 2) * v.pitch
        ax.add_patch(Rectangle((yk - v.w / 2, zc - v.l / 2), v.w, v.l, fc="white", ec=ink, lw=0.8))
    ax.text(0, zc + v.l / 2 + 2.5, "통풍 홈", ha="center", va="bottom", fontsize=8, color=sub)
    w_, h_ = tp.port_usb_c
    yc_, zc_ = tp.charger.y, torso.charger_z(P, T)
    ax.add_patch(Rectangle((yc_ - w_ / 2, zc_ - h_ / 2), w_, h_, fc="white", ec=ink, lw=1.0))
    ax.text(yc_, zc_ - h_ / 2 - 2.0, "충전 USB-C", ha="center", va="top", fontsize=8.5, color=ink)
    ax.add_patch(Circle((yb, zp), tp.button.hole_d / 2, fc="white", ec=ink, lw=1.0))
    ax.text(yb - 4.0, zp - 5.0, "주 전원 버튼\n(Ø%g)" % tp.button.hole_d, ha="center", va="top", fontsize=8.5, color=ink)
    ax.add_patch(Rectangle((S["y0"], S["z0"]), sm.size[1], sm.size[0], fc="none", ec="#0f766e", lw=1.0, ls="--"))
    ax.text(S["y1"] + 1.0, S["z1"] - 2.0, "스위치 모듈\n(안쪽, 점선)", ha="right", va="top", fontsize=8, color="#0f766e")
    for y, z in S["mounts"]:
        ax.add_patch(Circle((y, z), 1.0, fc="none", ec="#0f766e", lw=0.8))
    ax.add_patch(Circle((by, bz), sm.force_off_hole_d / 2, fc=red, ec=red, lw=1.0, zorder=5))
    ax.annotate(f"강제 끄기 구멍 Ø{sm.force_off_hole_d:g}", (by, bz), (by + 1.5, z1 + 6), fontsize=10.5, color=red, ha="center",
                arrowprops=dict(arrowstyle="-|>", color=red, lw=1.2))
    # 치수: 주 버튼에서, 윗덮개 아랫면에서, 오른쪽 벽에서
    zd = zp + 5.5
    ax.annotate("", (by, zd), (yb, zd), arrowprops=dict(arrowstyle="<|-|>", color=ink, lw=0.9, shrinkA=0, shrinkB=0))
    ax.text((by + yb) / 2, zd + 0.8, f"{abs(by - yb):.1f}", ha="center", va="bottom", fontsize=8.5, color=ink)
    ax.plot([by, by], [bz, zd + 0.5], color=ink, lw=0.5)
    ax.plot([yb, yb], [zp, zd + 0.5], color=ink, lw=0.5)
    yd = by + 7
    ax.annotate("", (yd, bz), (yd, z1), arrowprops=dict(arrowstyle="<|-|>", color=ink, lw=0.9, shrinkA=0, shrinkB=0))
    ax.text(yd + 1.2, (bz + z1) / 2, f"{z1 - bz:.1f}", ha="right", va="center", fontsize=8.5, color=ink)
    ax.plot([by, yd + 0.5], [bz, bz], color=ink, lw=0.5)
    ze = z0 - 6
    ax.annotate("", (by, ze), (-hw, ze), arrowprops=dict(arrowstyle="<|-|>", color=ink, lw=0.9, shrinkA=0, shrinkB=0))
    ax.text((by - hw) / 2, ze - 1.0, f"오른쪽 벽 바깥 면에서 {hw + by:.1f}", ha="center", va="top", fontsize=8.5, color=ink)
    ax.plot([by, by], [bz, ze - 0.5], color=ink, lw=0.5, ls=":")
    ax.text(hw + 6, z1 + 6, "뒤에서 본 몸통 뒤벽(mm) — 왼쪽이 로봇 왼쪽", ha="left", va="center", fontsize=11, color=ink, weight="bold")
    # 단면: 가로축 = 뒤(왼쪽) → 앞(오른쪽)
    xb = T["xb"]
    d = lambda x: x - xb                                    # 뒤벽 바깥 면에서의 깊이
    bx.set_aspect("equal")
    bx.set_xlim(-9, 14)
    bx.set_ylim(-12.5, 9.5)
    bx.axis("off")
    rh = sm.force_off_hole_d / 2
    for sgn in (-1, 1):
        bx.add_patch(Rectangle((0, sgn * rh if sgn > 0 else -8.5), tp.shell, 8.5 - rh, fc="#cfd3d9", ec=ink, lw=1.0))
    bx.text(tp.shell / 2, 8.9, f"뒤벽 {tp.shell:g}", ha="center", va="bottom", fontsize=8.5, color=ink)
    xt, xbot, xcomp = d(S["x_top"]), d(S["x_bot"]), d(S["x_comp"])
    bx.add_patch(Rectangle((xt, -8.5), xbot - xt, 17, fc="#2f7d4f", ec=ink, lw=1.0))
    bx.text(xbot + 0.6, -7.6, f"모듈 기판 {sm.size[2]:g}", ha="left", va="center", fontsize=8.5, color=ink)
    bt = d(S["x_top"] - sm.button.top_h)
    bh = sm.button.size[1] / 2
    bx.add_patch(Rectangle((bt, -bh), xt - bt, 2 * bh, fc="#f1f1f1", ec=ink, lw=1.0))
    bx.text(bt + (xt - bt) / 2, bh + 0.5, "기판 버튼", ha="center", va="bottom", fontsize=8, color=ink)
    bx.add_patch(Rectangle((xcomp, 4.2), xt - xcomp, 3.6, fc="#3a3f47", ec=ink, lw=0.8))
    bx.text((xcomp + xt) / 2, 8.1, "MOSFET", ha="center", va="bottom", fontsize=7.5, color=sub)
    bx.plot([-7.5, bt - 0.15], [0, 0], color=red, lw=2.2, solid_capstyle="round")
    bx.text(-7.5, 0.9, "클립 끝(Ø0.8~1.2)", ha="left", va="bottom", fontsize=9, color=red)
    yd2 = -9.6
    bx.annotate("", (0, yd2), (bt, yd2), arrowprops=dict(arrowstyle="<|-|>", color=ink, lw=0.9, shrinkA=0, shrinkB=0))
    bx.text(bt / 2, yd2 - 0.5, f"뒤벽 바깥 면 ~ 누름대 {S['button_depth']:.2f}", ha="center", va="top", fontsize=9.5, color=ink)
    bx.plot([0, 0], [-8.5, yd2 - 0.3], color=ink, lw=0.5)
    bx.plot([bt, bt], [-bh, yd2 - 0.3], color=ink, lw=0.5)
    bx.annotate("", (tp.shell, 3.0), (xt, 3.0), arrowprops=dict(arrowstyle="<|-|>", color=sub, lw=0.8, shrinkA=0, shrinkB=0))
    bx.text((tp.shell + xt) / 2, 3.3, f"받침 {sm.standoff:g}", ha="center", va="bottom", fontsize=8, color=sub)
    bx.text(-8.8, 9.0, "구멍을 지나는 단면(mm)\n왼쪽 = 로봇 뒤 바깥", ha="left", va="top", fontsize=10.5, color=ink, weight="bold")
    bx.text(xbot + 0.6, 0, "← 몸통 안쪽\n(선 납땜 면)", ha="left", va="center", fontsize=8, color=sub)
    fig.tight_layout()
    IMG.mkdir(parents=True, exist_ok=True)
    fig.savefig(IMG / "force_off.png", dpi=130)
    plt.close(fig)
    print(IMG / "force_off.png")


# ---------------------------------------------------------------- 배선도

def wiring():
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyBboxPatch

    from cad import figures  # noqa: F401 — 한글 글꼴
    IMG.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(14.5, 8.8))
    ax.set_xlim(0, 145)
    ax.set_ylim(0, 88)
    ax.axis("off")
    ink, sub, pw, sig = "#1f2328", "#5b616b", "#c2410c", "#1d4ed8"

    def box(x, y, w, h, title, lines=(), fc="#f6f7f9"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.3,rounding_size=1.2", fc=fc, ec=ink, lw=1.0))
        ax.text(x + w / 2, y + h - 2.0, title, ha="center", va="top", fontsize=10, color=ink, weight="bold")
        for i, t in enumerate(lines):
            ax.text(x + w / 2, y + h - 5.8 - 3.2 * i, t, ha="center", va="top", fontsize=7.5, color=sub)

    def wire(pts, color, label=None, lw=2.0, lp=None, ha="center"):
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=1)
        if label:
            x, y = lp or ((xs[0] + xs[1]) / 2, (ys[0] + ys[1]) / 2 + 1.0)
            ax.text(x, y, label, fontsize=7.3, color=color, ha=ha, va="bottom", bbox=dict(fc="white", ec="none", pad=0.4))

    box(3, 66, 23, 18, "충전 모듈", ["IP2369 45 W(3셀 = 6.2 kΩ)", "USB-C PD — 몸통 뒤", "전원을 끈 채로만 충전", "어댑터 30 W 이하"], fc="#eef6ff")
    box(3, 36, 23, 20, "배터리 팩", ["Molicel P28A 3S1P", "9.0~12.6 V · 2.8 Ah", "3S BMS(15 A 이상, 밸런싱)", "출력 XT30 암(16 AWG)"], fc="#fff4e5")
    box(30, 46, 15, 11, "퓨즈", ["미니 블레이드 15 A", "팩 + 선(인라인)"])
    box(50, 58, 30, 26, "스위치 모듈 — 뒤벽 안쪽", ["Pololu #2813(Big Pushbutton", "Power Switch, HP) · 2.7 g", "VIN → VOUT(8.6 mΩ, 55 °C에서 6 A)", "A = 켜기 전용 입력(GND로 당김)", "OFF = High(1 V 넘게)면 꺼짐", "기판 버튼 = 강제 끄기(뒤벽 구멍 Ø2)"], fc="#eaf7ee")
    box(50, 14, 30, 34, "전원 허브 — 만능기판 손납땜", ["26 × 9 구멍, 주문 기판 없음", "VDD · GND = 16 AWG 버스선", "JST B3B-EH-A × 7", "D1 · D2(1N4148): 버튼을", " 모듈 A와 OpenCR로 나눔", "R1 10 kΩ: OFF 풀다운", "XIAO ESP32S3 소켓 + D3(1N5819)"], fc="#fdf6e3")
    box(104, 54, 38, 30, "OpenCR 1.0", ["전원 입력 ← 스위치 모듈 VOUT · GND(20 AWG)", "TTL 포트 1개 ↔ 허브: DATA · GND만", "(VDD는 잇지 않는다)", "UART2 ↔ XIAO(1 Mbps) · 5 V → XIAO", "GPIO 입력: SENSE(버튼 눌림 = Low)", "GPIO 출력: OFF(끄기 순서 뒤 High)", "GPIO 입력: 폰 감지 스위치"])
    box(104, 20, 38, 20, "서보 버스 7가지(가지당 서보 3개 이하)", ["J1 왼팔(6–8) · J2 왼 골반(15–17)", "J3 왼 정강이(18–20) · J4 목(1·2)", "J5 오른 정강이(12–14) · J6 오른 골반(9–11)", "J7 오른팔(3–5) — EH 3핀: 1 GND · 2 VDD · 3 DATA"])
    box(84, 2, 20, 12, "주 전원 버튼", ["택트 스위치 6 × 6 × 5", "뒷벽(누름대가 벽과 같은 면)"])
    box(3, 8, 23, 12, "폰 감지 스위치", ["받침판 가운데 누름 스위치", "→ OpenCR GPIO 입력"])
    # 전원
    wire([(26, 52), (30, 52)], pw)
    wire([(45, 52), (47, 52), (47, 66), (50, 66)], pw, "XT30 → MR30 핀 1(W3) → VIN", lp=(46.4, 59.5), ha="right")
    wire([(26, 78), (50, 78)], pw, "BAT+ · BAT− → 모듈 VIN · GND(스위치 앞)", lw=1.6, lp=(38, 78.6))
    wire([(26, 42), (50, 42)], pw, "팩 − → XT30 → 허브 GND 버스선(W2)", lw=1.6, lp=(38, 42.6))
    wire([(68, 58), (68, 48)], pw, "VOUT → MR30 핀 2(W1) · GND(W4)", lp=(69.0, 51.8), ha="left")
    wire([(80, 74), (104, 74)], pw, "VOUT · GND(20 AWG)", lw=1.6, lp=(92, 74.6))
    wire([(80, 30), (104, 30)], pw, "VDD · GND · DATA × 7", lp=(92, 30.6))
    # 신호
    wire([(60, 58), (60, 48)], sig, "A · OFF", lw=1.4, lp=(59.0, 51.8), ha="right")
    wire([(80, 44), (90, 44), (90, 64), (104, 64)], sig, "DATA · GND(TTL) · UART2 · 5 V", lw=1.4, lp=(97, 64.6))
    wire([(80, 38), (95, 38), (95, 58), (104, 58)], sig, "SENSE → GPIO 입력\nOFF ← GPIO 출력", lw=1.4, lp=(96.2, 45.5), ha="left")
    wire([(94, 14), (94, 17), (80, 17)], sig, "BTN · GND", lw=1.4, lp=(87, 17.5))
    wire([(26, 14), (44, 14), (44, 5), (80, 5), (80, 0.8), (143.5, 0.8), (143.5, 62), (142, 62)], sig, "폰 감지", lw=1.2, lp=(36, 14.6))
    ax.plot([], [], color=pw, lw=2, label="전원(배터리 전압)")
    ax.plot([], [], color=sig, lw=1.4, label="신호")
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, -0.02), frameon=False, fontsize=8, ncol=2)
    ax.set_title("배선도 — 상용 스위치 모듈 + 만능기판 허브(SPEC v1.17 7장)", fontsize=12, color=ink, loc="left")
    fig.tight_layout()
    fig.savefig(IMG / "wiring.png", dpi=130)
    plt.close(fig)
    print(IMG / "wiring.png")


# ---------------------------------------------------------------- BOM

def bom_counts(P=None) -> dict:
    """BOM 수량: 나사 규격별(목록) + 부속 + 서보 종류별."""
    from cad import fasteners as fz
    from cad.assemblies import robot
    P = P or load()
    c = Counter(s.spec for s in fz.inventory(P))
    for name, _, n, _ in fz.extras(P):
        c[name.split("(")[0] if name.startswith("아이들러") else name] += 0
        c[name] += n
    kinds = Counter(fz.servo_kind(P, j) for j in robot.all_mounts(P))
    return {"fasteners": dict(c), "servos": dict(kinds)}


def bom():
    P = load()
    data = yaml.safe_load(fill((DOC / "bom.yaml").read_text(encoding="utf-8"), tokens(P)))
    cnt = bom_counts(P)
    out = [data["head"].rstrip(), ""]
    total = {"KRW": 0.0, "USD": 0.0}
    opt = {"KRW": 0.0, "USD": 0.0}
    unknown = 0
    for sec in data["sections"]:
        out += [f"## {sec['title']}", ""]
        if sec.get("note"):
            out += [sec["note"].rstrip(), ""]
        out += ["| 품목 | 규격 | 쓰는 곳 | 수량 | 단가 | 합계 | 구매처 · 확인 | 대체품 · 비고 |", "| --- | --- | --- | --- | --- | --- | --- | --- |"]
        sub = {"KRW": 0.0, "USD": 0.0}
        for it in sec["items"]:
            n = it.get("qty")
            used = it.get("used", "")
            if n is None:
                use = cnt["fasteners"].get(it["count_of"], 0)
                n = use + int(it.get("spare", 0))
                used += f" — 쓰는 수 {use}" + (f" + 여분 {it['spare']}" if it.get("spare") else "")
            price, cur = it.get("price"), it.get("cur", "KRW")
            if price is None:
                unit, line = it.get("price_note", "미확인"), "–"
                unknown += 1
            else:
                tot = price * n
                unit = f"{price:,.0f}원" if cur == "KRW" else f"US${price:,.2f}"
                fmt = f"{tot:,.0f}원" if cur == "KRW" else f"US${tot:,.2f}"
                if it.get("owned"):
                    line = f"(보유 — {fmt})"
                elif it.get("optional"):
                    line = f"(선택 — {fmt})"
                    opt[cur] += tot
                else:
                    line = fmt
                    sub[cur] += tot
            out.append(f"| {it['name']} | {it.get('spec', '')} | {used} | {n} | {unit} | {line} | {it.get('source', '')} | {it.get('alt', '')} |")
        parts = [f"{sub['KRW']:,.0f}원"] if sub["KRW"] else []
        if sub["USD"]:
            parts.append(f"US${sub['USD']:,.2f}")
        out += ["", "소계(값을 확인한 줄, 선택·보유 제외): **" + (" + ".join(parts) if parts else "–") + "**", ""]
        for c in total:
            total[c] += sub[c]
    out += ["## 합계", "",
            f"값을 확인한 줄만 더해 **{total['KRW']:,.0f}원 + US${total['USD']:,.2f}**(선택 품목 {opt['KRW']:,.0f}원과 보유품은 뺌, 달러는 원화로 바꾸지 않았다 — 환율을 확인하지 않음).",
            f"'미확인' {unknown}줄(배터리 팩 견적, 전선·커넥터·소액 나사·소모품)은 여기에 들어 있지 않다.", "",
            data["tail"].rstrip(), ""]
    (DOC / "bom.md").write_text("\n".join(out), encoding="utf-8")
    print("hardware/assembly/bom.md", len(out), "줄, 합계", total, "선택", opt, "미확인", unknown)


# ---------------------------------------------------------------- 출력 목록

UP_KO = {"+x": "앞(+x)을 위로", "-x": "뒤(−x)를 위로(앞면이 베드)", "+y": "왼쪽(+y)을 위로", "-y": "오른쪽(−y)을 위로", "+z": "위(+z)를 위로(바닥면이 베드)",
         "-z": "아래(−z)를 위로(뒤집어서)"}
ORDER = ["l_thigh", "l_hip_yaw_link", "l_shin", "l_ankle_link", "l_foot", "l_hip_roll_link", "l_shoulder", "l_upper_arm", "l_forearm",
         "l_shoulder_shelf", "neck_bracket", "head_tilt_bracket", "head_mount", "head_rest", "torso_top", "torso_back", "torso_front"]


def _minutes(t: str) -> int:
    m = 0
    for tok in t.split():
        if tok.endswith("d"):
            m += int(tok[:-1]) * 1440
        elif tok.endswith("h"):
            m += int(tok[:-1]) * 60
        elif tok.endswith("m"):
            m += int(tok[:-1])
    return m


def prints():
    P = load()
    M = json.loads((ROOT / "out" / "reports" / "stage21_mass.json").read_text(encoding="utf-8"))
    S = json.loads((ROOT / "out" / "reports" / "stage2.json").read_text(encoding="utf-8"))
    mass = {r["part"]: r for r in M["rows"]}
    chk = {r["name"]: r for r in S["print"]}
    s = P.print.slicer_mass_settings
    head = (DOC / "print_head.md").read_text(encoding="utf-8")
    out = [head.rstrip(), "",
           "| 순서 | 부품 | 수량 | 출력 방향 | 베드 위 크기 mm | 서포트 | 채움 | 시간(개당) | 질량 g(개당) | 메모 |", "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    tot_m = tot_g = 0.0
    for k, name in enumerate(ORDER, 1):
        r, c = mass[name], chk[name]
        n = 2 if name.startswith("l_") else 1
        sup = "없음" if c["support_mm2"] < 1 else f"{c['support_mm2']:.0f} mm²(맞닿지 않는 면)"
        fill = f"{int(s.forearm_infill)}%" if "forearm" in name else f"{int(s.infill)}%"
        sx, sy, sz = c["size"]
        note = c["note"].split(". ")[0][:80]
        nm = PART_KO.get(name[2:] if name.startswith("l_") else name, name) + (" (좌·우 거울)" if n == 2 else "")
        out.append(f"| {k} | {nm} `{name}` | {n} | {UP_KO[c['up']]} | {sx:.0f} × {sy:.0f} × {sz:.0f} | {sup} | {fill} | {r['time'].rsplit(' ', 1)[0]} | {r['slicer_g']:.2f} | {note} |")
        tot_m += _minutes(r["time"]) * n
        tot_g += r["slicer_g"] * n
    out += ["", f"합계: 27개 · 출력 시간 약 **{tot_m / 60:.0f}시간** · 필라멘트 **{tot_g:.0f} g**(서포트·실패분 제외 — 1 kg 한 롤로 되지만 여유로 2롤을 권한다).", "",
            (DOC / "print_tail.md").read_text(encoding="utf-8").rstrip(), ""]
    (DOC / "print_list.md").write_text("\n".join(out), encoding="utf-8")
    print("hardware/assembly/print_list.md", len(out), "줄", round(tot_m / 60, 1), "h", round(tot_g, 1), "g")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "all"
    if cmd in ("renders", "all"):
        renders(sys.argv[2:] or None)
    if cmd in ("wiring", "all"):
        wiring()
    if cmd in ("hub", "all"):
        hub()
        force_off()
    if cmd in ("manual", "all"):
        manual()
    if cmd in ("bom", "all"):
        bom()
    if cmd in ("prints", "all"):
        prints()
