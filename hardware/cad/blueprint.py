"""조립·설계도 웹페이지의 데이터 — out/blueprint/data/.

부품마다 (1) 형상 요소(붙이는·빼는 기본 형상 — CAD가 쓰는 값 그대로) (2) 여섯 방향 투영 선(숨은선 가림) (3) 3D 메시를 뽑고,
관절 축·서보 자리·조립 단계·나사·출력 목록·케이블·만능기판 표를 robot.json 하나에 모은다. 숫자는 모두 params와 CAD에서 오고
(조립 설명서 docs/assembly/README.md의 1·2·4·5·6·7장, BOM, 출력 목록, 펌웨어 README의 글도 블록으로 바꿔 같이 싣는다 — 페이지만 보고 조립할 수 있게)
페이지(web/blueprint/index.html)는 이 json만 읽는다 — 설계가 바뀌면 이 명령을 다시 돌리고 같은 주소에 다시 올린다.

python -m cad.blueprint            전부(약 1분) → out/blueprint/data/*.json, out/blueprint/img/*.webp, out/blueprint/index.html
"""
from __future__ import annotations

import base64
import json
import os
import re
import shutil
import subprocess
import sys
import time
from collections import Counter, OrderedDict
from pathlib import Path

import numpy as np

from cad.params import load

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "out" / "blueprint"
DOC = ROOT / "hardware" / "assembly"
WEB = ROOT / "software" / "web" / "blueprint"

VIEWS = OrderedDict([              # 이름 → (눈이 있는 쪽 방향, 화면에 놓이는 두 축)
    ("front", ((1, 0, 0), "yz")), ("back", ((-1, 0, 0), "yz")),
    ("left", ((0, 1, 0), "xz")), ("right", ((0, -1, 0), "xz")),
    ("top", ((0, 0, 1), "xy")), ("bottom", ((0, 0, -1), "xy"))])
EYE = 1000.0                       # 투영할 때 눈까지 거리(평행 투영이라 값은 결과와 무관)
MESH_TOL, MESH_ANG = 0.06, 0.30    # 메시 거칠기(mm, rad) — 화면용
SKIP = ("electronics_misc",)       # 질량 자리값 상자(형상 없음)
KIND_KO = {"bracket": "출력 부품", "shell": "출력 부품", "head": "출력 부품", "hand": "출력 부품", "foot": "출력 부품", "servo": "서보",
           "pcb": "보드", "battery": "배터리", "phone": "폰", "magnet": "MagSafe 링", "pad": "패드"}
MISC_KO = {"opencr": "OpenCR 1.0", "battery": "배터리 팩 3S1P", "power_hub": "전원 허브(만능기판)", "xiao": "XIAO ESP32S3",
           "switch_module": "스위치 모듈 Pololu #2813", "charger": "충전 모듈 IP2369", "phone": "폰(가장 큰 대상 외곽)",
           "magsafe_ring": "MagSafe 링 모듈", "head_friction_pad": "받침판 마찰 패드", "head_rest_pads": "아래 받침 패드",
           "l_foot_pad": "왼쪽 발바닥 패드", "r_foot_pad": "오른쪽 발바닥 패드"}
MISC_BASIS = {                      # 출력하지 않는 부품의 모양이 어디서 왔는지(페이지 표) — 형상은 cad/parts/bought.py, STEP은 python -m cad.bought
    "opencr": "공식 STEP REV H에서 잰 외곽: 기판(모서리 R2, 구멍 Ø4 넷) + 커넥터·헤더·큰 콘덴서",
    "battery": "P28A 데이터시트 최대 치수 + 팩 주문 그림: 1열 3단을 감싼 외곽 + 맨 위 BMS 자리 8",
    "power_hub": "만능기판 배치 + JST EH 데이터시트: 기판 + 포트 7 · XIAO 소켓 2줄 · 핀 헤더 2",
    "xiao": "Seeed 공식 3D 모델에서 잰 외곽: 기판 + USB-C + 차폐 캔(소켓 위 핀 헤더 받침 2.54만큼 뜬다)",
    "switch_module": "Pololu 공식 STEP 그대로",
    "charger": "사용자가 준 모델(GrabCAD)에서 잰 외곽: 기판 38 × 28 × 1.6(구멍 Ø2.5 셋) + USB-C + 인덕터 + 콘덴서 6. 예약 공간은 판매처 표기 40 × 37 × 8 그대로",
    "phone": "설계 외곽 — 대상 폰 가운데 가장 큰 것(케이스를 씌운 1호기 폰 실측은 아직)",
    "magsafe_ring": "제품 이름의 치수(실측 전)",
    "head_friction_pad": "설계 값", "head_rest_pads": "설계 값", "l_foot_pad": "설계 값(발판 둘레 띠)", "r_foot_pad": "설계 값(발판 둘레 띠)",
}
FINISH = {                          # 기본 형상(붙이기 − 빼기) 밖에서 하는 마무리 — cad/parts의 정밀 형상 함수가 하는 일을 글로
    "l_forearm": ["손 상자(붙이는 형상의 마지막 몸체 상자)는 손목이 붙는 윗면 모서리만 빼고 모든 모서리를 45° 모따기 {hand_chamfer:g} mm.",
                  "손·손목 속 빈 곳: 벽 {cv_wall:g} mm를 남긴 세로 상자 + 그 위 45° 지붕(마루가 x 방향). 바닥은 모따기 위 {cv_floor:g} mm, "
                  "지붕 끝은 아랫판 아래 {cv_skin:g} mm. 겉모양은 그대로다."],
    "head_mount": ["링 홈은 고리 모양이다: 바깥 원기둥(빼는 형상 1번)을 판 뒤, 안쪽 섬(Ø{ring_in:g}, 같은 깊이)을 다시 붙인다."],
    "l_shoulder_shelf": ["끝 상자(붙이는 형상 1번)의 끝면(y가 큰 쪽)을 {bevel:g}° 기울인다: 높이 z = {bevel_z:g}에서 원래 끝면과 같은 y, "
                         "아래 모서리가 더 나오고 위 모서리는 들어간다."],
    "torso_top": ["어깨 피치 막이(정지턱 가운데 앞 {skip}개를 뺀 나머지)를 한 덩어리로 합친 뒤 모서리를 R{r:g}로 둥글린다. "
                  "덮개 아랫면(z = {kz:g})과 몸통 옆벽 바깥 면(|y| = {ky:g})에 놓인 모서리는 둥글리지 않는다."],
}


SKELETON = ('<!doctype html><html><head><meta charset=utf8><meta name=viewport content="width=device-width,initial-scale=1,viewport-fit=cover">'
            '<style>:root{color-scheme:light;box-sizing:border-box;padding-top:env(safe-area-inset-top,0px);padding-bottom:env(safe-area-inset-bottom,0px)}'
            'html{scroll-padding-top:env(safe-area-inset-top,0px)}body{margin:0;padding:0;font:14px -apple-system,BlinkMacSystemFont,sans-serif;background:#fff;color:#000}'
            'img{max-width:100%}[hidden]:not([hidden=until-found i]){display:none!important}</style></head><body>\n')


NOTE = {"l_foot": "발판을 베드에. 안쪽 앞·뒤 모서리의 둥글림은 붙이는 형상의 원기둥으로 만든다."}     # 개발용 메모를 페이지 글로 고친 것


def spec_version() -> str:
    """SPEC.md 첫 줄의 판 번호('v1.18') — 손으로 적지 않는다."""
    import re
    m = re.search(r"설계서 (v[0-9.]+)", (ROOT / "docs" / "SPEC.md").read_text(encoding="utf-8").splitlines()[0])
    return m.group(1) if m else "?"


def _r(v, n=3):
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_r(x, n) for x in v]
    f = round(float(v), n)
    return 0.0 if f == 0 else f


def _b64(a: np.ndarray) -> str:
    return base64.b64encode(a.tobytes()).decode("ascii")


# ---------------------------------------------------------------- 투영(숨은선 가림)

def _calib(c, eye, up, i):
    """보는 방향에 수직인 base 축 i가 화면 좌표에서 가리키는 벡터(길이 1 mm당)."""
    from build123d import Edge
    q = list(c)
    q[i] += 10.0
    vis, hid = Edge.make_line(tuple(c), tuple(q)).project_to_viewport(eye, viewport_up=up, look_at=tuple(c))
    e = (list(vis) + list(hid))[0]
    pts = [np.array([p.X, p.Y]) for p in (e @ 0, e @ 1)]
    tip = max(pts, key=lambda p: float(np.linalg.norm(p)))
    return tip / float(tip @ tip) * 10.0   # 화면 벡터와 내적하면 base 좌표 차(mm): 10 mm 선분이 화면에서 tip만큼


def _poly(e, to2):
    from build123d import GeomType, PositionMode
    try:
        if e.geom_type == GeomType.LINE:
            ts = (0.0, 1.0)
        else:
            ts = np.linspace(0.0, 1.0, int(min(48, max(8, e.length / 0.6))) + 1)
        out = []
        for t in ts:
            p = e.position_at(float(t), position_mode=PositionMode.PARAMETER)
            out += to2(p.X, p.Y)
        return out
    except Exception:                      # 길이 0에 가까운 투영 선(OCC가 점을 못 잡음)은 버린다
        return []


def project(shape, c, hidden=True) -> dict:
    """여섯 방향 투영 선. 값은 화면 좌표가 아니라 base 좌표의 두 축(yz·xz·xy)이라 치수를 그대로 읽을 수 있다."""
    out = {}
    for name, (d, plane) in VIEWS.items():
        eye = tuple(c[k] + EYE * d[k] for k in range(3))
        up = (0, 0, 1) if d[2] == 0 else (1, 0, 0)
        i1, i2 = "xyz".index(plane[0]), "xyz".index(plane[1])
        b1, b2 = _calib(c, eye, up, i1), _calib(c, eye, up, i2)

        def to2(u, v, b1=b1, b2=b2, i1=i1, i2=i2):
            return [round(c[i1] + float(u * b1[0] + v * b1[1]), 2), round(c[i2] + float(u * b2[0] + v * b2[1]), 2)]
        vis, hid = shape.project_to_viewport(eye, viewport_up=up, look_at=tuple(c))
        rec = {"v": [q for q in (_poly(e, to2) for e in vis) if len(q) >= 4]}
        if hidden:
            rec["h"] = [q for q in (_poly(e, to2) for e in hid) if len(q) >= 4]
        out[name] = rec
    return out


# ---------------------------------------------------------------- 메시

def mesh(shape, tol=MESH_TOL, ang=MESH_ANG) -> dict:
    from cad.render import tessellate
    V, F = tessellate(shape, tol, ang)
    key = np.round(V, 4)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)        # 같은 자리 꼭짓점 합치기
    F = inv.reshape(-1)[F]
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    lo, hi = uniq.min(0), uniq.max(0)
    span = np.where(hi - lo < 1e-9, 1.0, hi - lo)
    q = np.round((uniq - lo) / span * 65535.0).astype("<u2")
    idx = F.astype("<u2" if len(uniq) < 65536 else "<u4")
    return {"lo": _r(lo), "hi": _r(hi), "nv": int(len(uniq)), "nt": int(len(F)), "w": int(idx.itemsize), "v": _b64(q), "i": _b64(idx)}


# ---------------------------------------------------------------- 형상 요소

def _prim(p) -> dict:
    d = {"k": p.kind, "c": _r(p.center), "s": _r(p.size), "a": p.axis}
    if p.kind == "obox":
        d["u"] = _r(p.u, 5)
    return d


def _into_ko(into: str) -> str:
    from cad.docs51 import joint_ko, ko
    bits = into.split()
    if len(bits) == 2:
        face = {"horn": "혼", "idler": "아이들러"}.get(bits[1], f"몸체 {bits[1].replace('-', '−')} 면")
        return f"{joint_ko(bits[0])} 서보 {face}"
    return ko(into)


def features(P, part, screws, n_stop: int, n_guard: int) -> dict:
    """부품의 붙이는·빼는 형상 목록 + 쓰임 표시. 나사 구멍은 나사 목록(cad/fasteners.py)의 자리와 맞춰 규격을 단다."""
    tp = P.torso_parts
    m3 = P.fasteners_m3
    known = [(m3.insert.hole_d, "M3 열압입 인서트 자리"), (m3.clear_d, "M3 통과 구멍"), (tp.hub_board.screw.hole_d, "M2 직접 나사 구멍(허브 받침)"),
             (tp.switch_module.force_off_hole_d, "Ø2.0 구멍")]
    slit_w = float(P.frame.slide_groove.cable_slit.w)
    add = []
    n_body = len(part.add) - n_stop - n_guard
    for k, p in enumerate(part.add):
        d = _prim(p)
        d["t"] = "몸체" if k < n_body else "정지턱" if k < n_body + n_stop else "가드"
        add.append(d)
    cut = []
    for p in part.cut:
        d = _prim(p)
        if p.kind in ("cyl", "cone"):
            k = "xyz".index(p.axis)
            for s in screws:
                if s.axis != p.axis:
                    continue
                if all(abs(s.p_seat[i] - p.center[i]) < 0.02 for i in range(3) if i != k):
                    lo, hi = p.bounds()
                    if lo[k] - 0.6 <= s.p_seat[k] <= hi[k] + 0.6 or lo[k] - 0.6 <= s.p_open[k] <= hi[k] + 0.6:
                        d["sc"] = s.spec
                        d["into"] = _into_ko(s.into)
                        break
        if p.kind == "cone":
            d["t"] = "접시머리 자리"
        elif p.kind == "obox":
            d["t"] = "케이블 틈" if abs(p.size[1] - slit_w) < 1e-6 else "끼움 홈"
        elif p.kind == "cyl":
            d["t"] = "나사 구멍" if "sc" in d else next((n for v, n in known if abs(2 * p.size[0] - float(v)) < 1e-6), "구멍")
        else:
            d["t"] = "홈·창"
        cut.append(d)
    return {"add": add, "cut": cut}


# ---------------------------------------------------------------- 그림

def images() -> dict:
    """조립 단계 그림과 배선 그림을 webp로(긴 변 1400 이하)."""
    from PIL import Image
    dst = OUT / "img"
    dst.mkdir(parents=True, exist_ok=True)
    out = {}
    for name, src in [(p.stem, p) for p in sorted((DOC / "img").glob("*.png"))] + list(EXTRA_IMG.items()):
        im = Image.open(src).convert("RGB")
        w, h = im.size
        s = min(1.0, 1400.0 / max(w, h))
        if s < 1.0:
            im = im.resize((round(w * s), round(h * s)), Image.LANCZOS)
        im.save(dst / f"{name}.webp", "WEBP", quality=82, method=6)
        out[name] = [im.size[0], im.size[1]]
    return out


# ---------------------------------------------------------------- 글(조립 설명서 · BOM · 출력 목록 · 펌웨어 README)

DOC_LINKS = {"bom.md": "#buy", "print_list.md": "#prints"}     # 페이지에 실린 문서로 가는 링크는 그 탭으로
EXTRA_IMG = {"battery_pack": ROOT / "docs" / "reports" / "stage21" / "battery_pack.png"}     # 설명서 그림 폴더 밖에서 싣는 그림: 배터리 팩 주문 그림(python -m cad.battery_drawing)
MANUAL = ("prep", "servo", "asm", "wiring", "real", "care", "bringup")     # 조립 설명서의 장에서 온 절(글 속의 '4-2장' 같은 번호가 가리키는 곳)
_ROW = re.compile(r"^(\s*)(-|\d+\.) (.*)$")
_SEP = re.compile(r"^\|\s*:?-{3,}")
_LINK = re.compile(r"(?<!!)\[([^\]]+)\]\(([^)\s]+)\)")
_PLAIN = re.compile(r"\*\*|`|\[([^\]]+)\]\([^)\s]+\)")


def _relink(s: str, base: Path) -> str:
    """글 속 링크: http는 그대로, 페이지에 실린 문서는 탭으로, 그 밖의 저장소 파일은 링크를 풀고 경로를 적는다(페이지에서는 열 수 없다)."""
    def sub(m):
        text, url = m.group(1), m.group(2)
        if url.startswith(("http://", "https://", "#")):
            return m.group(0)
        if url in DOC_LINKS:
            return f"[{text}]({DOC_LINKS[url]})"
        path = Path(os.path.normpath(base / url)).relative_to(ROOT).as_posix()
        return f"저장소 `{path}`" if "/" in text or text.endswith(".md") else f"{text}(저장소 `{path}`)"      # 글이 이미 경로면 한 번만 적는다
    return _LINK.sub(sub, s)


def plain(s: str) -> str:
    """글 속 꾸밈(**굵게**, `코드`, [글](주소))을 뗀 글자 — 표시 열쇠에 쓴다."""
    return _PLAIN.sub(lambda m: m.group(1) or "", s).strip()


def md_blocks(text: str, base: Path = DOC) -> list:
    """md 문서를 페이지가 그리는 블록 목록으로 — 제목(h) · 문단(p) · 목록(ul·ol, 한 단 안쪽까지) · 표(table) · 그림(img) · 코드(code).
    글 속 꾸밈은 문자열에 그대로 두고 페이지가 그린다. 문서에 쓰인 문법만 다룬다(인용 · 가로줄 · HTML은 없다)."""
    L = text.replace("\r\n", "\n").split("\n")
    out, i, n = [], 0, len(L)

    def cells(ln):
        return [_relink(c.strip(), base) for c in ln.strip().strip("|").split("|")]

    def kind_of(m):
        return "ul" if m.group(2) == "-" else "ol"

    while i < n:
        ln = L[i]
        if not ln.strip():
            i += 1
            continue
        if ln.startswith("```"):
            j = i + 1
            while j < n and not L[j].startswith("```"):
                j += 1
            out.append({"t": "code", "s": "\n".join(L[i + 1:j])})
            i = j + 1
            continue
        m = re.match(r"^(#{1,4}) (.+)$", ln)
        if m:
            out.append({"t": "h", "n": len(m.group(1)), "s": _relink(m.group(2).strip(), base)})
            i += 1
            continue
        m = re.match(r"^!\[([^\]]*)\]\(([^)]+)\)\s*$", ln)
        if m:
            out.append({"t": "img", "alt": m.group(1), "name": Path(m.group(2)).stem})
            i += 1
            continue
        if ln.startswith("|") and i + 1 < n and _SEP.match(L[i + 1]):
            j = i + 2
            while j < n and L[j].startswith("|"):
                j += 1
            out.append({"t": "table", "head": cells(ln), "rows": [cells(r) for r in L[i + 2:j]]})
            i = j
            continue
        m = _ROW.match(ln)
        if m and not m.group(1):
            kind, items, j = kind_of(m), [], i
            while j < n:
                m2 = _ROW.match(L[j])
                nxt = _ROW.match(L[j + 1]) if j + 1 < n else None
                if m2 and not m2.group(1):
                    if kind_of(m2) != kind:
                        break
                    items.append({"s": m2.group(3).strip()})
                elif m2 and items:                                       # 한 단 안쪽 목록
                    items[-1].setdefault("sub", []).append(m2.group(3).strip())
                elif L[j].startswith(" ") and L[j].strip() and items:    # 앞 줄에 이어지는 줄
                    it = items[-1]
                    if "sub" in it:
                        it["sub"][-1] += " " + L[j].strip()
                    else:
                        it["s"] += " " + L[j].strip()
                elif not L[j].strip() and nxt and not nxt.group(1) and kind_of(nxt) == kind:
                    pass                                                 # 같은 목록 안의 빈 줄
                else:
                    break
                j += 1
            for it in items:
                it["s"] = _relink(it["s"], base)
                if "sub" in it:
                    it["sub"] = [_relink(s, base) for s in it["sub"]]
            out.append({"t": kind, "items": items})
            i = j
            continue
        j = i + 1
        while j < n and L[j].strip() and not L[j].startswith(("```", "#", "|", "![")) and not (_ROW.match(L[j]) and not _ROW.match(L[j]).group(1)):
            j += 1
        out.append({"t": "p", "s": _relink(" ".join(s.strip() for s in L[i:j]), base)})
        i = j
    return out


def _cut(blocks: list, level: int, starts: str) -> list:
    """수준 level의 제목이 starts로 시작하는 절(제목은 빼고, 다음 같은·윗 수준 제목 앞까지)."""
    for k, b in enumerate(blocks):
        if b["t"] == "h" and b["n"] == level and b["s"].startswith(starts):
            j = k + 1
            while j < len(blocks) and not (blocks[j]["t"] == "h" and blocks[j]["n"] <= level):
                j += 1
            return blocks[k + 1:j]
    raise KeyError(f"문서에 '{starts}' 절이 없다")


def _finish(name: str, blocks: list, shift: int = 0) -> list:
    """한 절의 블록을 페이지에 맞춘다: 제목 수준(절 안의 첫 수준 = 3)과 닻 이름('4-2. …' → c4-2), 따라 하며 표시할 표·목록의 열쇠(ck·keys).
    열쇠는 줄의 첫 칸 글자에서 만든다 — 판이 바뀌어 줄이 늘거나 순서가 바뀌어도 표시가 다른 줄로 옮겨 가지 않는다."""
    out, seen, prev = [], {}, None

    def keys(ns, texts):
        ks = []
        for s in texts:
            k = f"{ns}|{plain(s)[:36]}"
            seen[k] = seen.get(k, 0) + 1
            ks.append(k if seen[k] == 1 else f"{k}#{seen[k]}")
        return ks

    for b in blocks:
        b = dict(b)
        if b["t"] == "h":
            b["n"] = max(3, b["n"] + shift)
            m = re.match(r"^(\d+)-(\d+)\. ", plain(b["s"])) if name in MANUAL else None      # 설명서의 '4-2. …'만 장 번호 닻(c4-2)
            b["id"] = f"c{m.group(1)}-{m.group(2)}" if m else f"{name}-{sum(1 for x in out if x['t'] == 'h') + 1}"
        elif b["t"] == "table":
            ns = {"품목": "buy", "ID": "servo"}.get(b["head"][0])
            if b["head"][0] == "#":
                ns = "real" if name == "real" else "fw"
            if ns:
                b["ck"], b["keys"] = ns, keys(ns, [r[0] for r in b["rows"]])
        elif b["t"] == "ol":
            lead = plain(prev["s"]) if prev is not None and prev["t"] in ("p", "h") else ""
            ns = None
            if name == "bringup":
                ns = "bringup"
            elif name == "prep" and lead.startswith("미리 해 둘 일"):
                ns = "prep"
            elif name == "wiring" and lead.startswith("납땜 순서"):
                ns = "hub"
            elif name == "wiring" and lead.startswith("다 만든 뒤 테스터로 확인"):
                ns = "hubtest"
            if ns:
                b["ck"], b["keys"] = ns, keys(ns, [it["s"] for it in b["items"]])
        out.append(b)
        prev = b
    return out


def docs() -> dict:
    """페이지에 싣는 글: 조립 설명서 1 · 2 · 4 · 5 · 6 · 7장(3장은 단계 자료로 따로 싣는다), BOM, 출력 목록, 펌웨어 README의 두 절."""
    def rd(path):
        return path.read_text(encoding="utf-8")
    man = md_blocks(rd(DOC / "README.md"))
    bom = md_blocks(rd(DOC / "bom.md"))
    prn = md_blocks(rd(DOC / "print_list.md"))
    fw = md_blocks(rd(ROOT / "software" / "firmware" / "README.md"), ROOT / "software" / "firmware")
    k = next(i for i, b in enumerate(prn) if b["t"] == "table" and b["head"][0] == "순서")
    ch3 = _cut(man, 2, "3. ")
    out = {
        "check_line": next(b["s"] for b in man if b["t"] == "p" and b["s"].startswith("조립 검사 결과")),
        "prep": _finish("prep", _cut(man, 2, "1. ")), "servo": _finish("servo", _cut(man, 2, "2. ")),
        "asm": _finish("asm", ch3[:next(i for i, b in enumerate(ch3) if b["t"] == "h")]),
        "wiring": _finish("wiring", _cut(man, 2, "4. ")), "real": _finish("real", _cut(man, 2, "5. ")),
        "care": _finish("care", _cut(man, 2, "6. ")), "bringup": _finish("bringup", _cut(man, 2, "7. ")),
        "bom": _finish("bom", bom[1:], 1), "prints_head": _finish("prints", prn[1:k], 1), "prints_tail": _finish("printnote", prn[k + 1:], 1),
        "fw": _finish("fw", _cut(fw, 2, "보드에 올리기")), "moves": _finish("moves", _cut(fw, 2, "몸짓")),
    }
    k = next(i for i, b in enumerate(out["bom"]) if b["t"] == "table" and any(plain(r[0]).startswith("배터리 팩") for r in b["rows"]))
    out["bom"].insert(k + 1, {"t": "img", "name": "battery_pack",                # 팩 업체에 보내는 한 장 — BOM에는 파일 이름만 있다
                              "alt": "배터리 팩 주문 그림: 팩 업체에 보내는 한 장(최대 외형, BMS 자리, 출력선과 XT30 — 저장소 docs/reports/stage21/battery_pack.pdf와 같은 그림)"})
    need = {"prep": "prep", "servo": "servo", "wiring": "hub", "real": "real", "bringup": "bringup", "bom": "buy", "fw": "fw"}
    for sec, ns in need.items():                                         # 문서 모양이 바뀌어 표시 줄이 사라지면 여기서 멈춘다
        assert any(b.get("ck") == ns for b in out[sec]), f"'{sec}' 절에 따라 하며 표시할 줄({ns})이 없다 — 문서 모양이 바뀌었다"
    return out


# ---------------------------------------------------------------- 전체

def build(log=print) -> dict:
    from build123d import Compound
    from cad import cables, fasteners
    from cad.assemblies import robot
    from cad.assembly51 import Scene, _screw_key, groove_world
    from cad.docs51 import IDS, ORDER, TOOL_KO, UP_KO, _minutes, _screw_table, _walk, hub_data, joint_ko, ko, servo_rows
    from cad.parts import xl430
    from cad.parts.stops import stop_prims

    t0 = time.time()
    P = load()
    sc = Scene(P)
    data = OUT / "data"
    if data.exists():
        shutil.rmtree(data)                                  # 이 명령이 만든 폴더(지난 결과)만 지운다
    (data / "parts").mkdir(parents=True)
    links = robot.links(P)
    mounts = robot.all_mounts(P)
    allp = [p for p in robot.part_list(P) if p.kind not in ("horn", "keepout") and p.name not in SKIP]
    byname = {p.name: p for p in allp}
    inv = fasteners.inventory(P)
    by_part = {}
    for s in inv:
        by_part.setdefault(s.part, []).append(s)

    # ---- 부품 도면(왼쪽·가운데 출력 부품) ----
    M = json.loads((ROOT / "out" / "reports" / "stage21_mass.json").read_text(encoding="utf-8"))
    S2 = json.loads((ROOT / "out" / "reports" / "stage2.json").read_text(encoding="utf-8"))
    slicer = {r["part"]: r for r in M["rows"]}
    pchk = {r["name"]: r for r in S2["print"]}
    sm = P.print.slicer_mass_settings
    from cad.parts.stops import guard_entries
    guard_n = {name: len(guard_entries(P, name)) for name in ORDER}
    meshes = {}
    drawn = []
    for order, name in enumerate(ORDER, 1):
        p = byname[name]
        solid = p.solid
        bb = solid.bounding_box()
        lo, hi = (bb.min.X, bb.min.Y, bb.min.Z), (bb.max.X, bb.max.Y, bb.max.Z)
        c = tuple((a + b) / 2 for a, b in zip(lo, hi))
        n_all = len(stop_prims(P, name))
        ng = min(guard_n.get(name, 0), n_all)
        feat = features(P, p, by_part.get(name, []), n_all - ng, ng)
        L = links[p.link]
        axes = []
        for ln_, lk in links.items():
            if lk.joint and (ln_ == p.link or lk.parent == p.link):
                axes.append({"j": lk.joint, "ko": joint_ko(lk.joint), "o": _r(lk.origin), "a": "xyz"[[i for i, v in enumerate(lk.axis) if v][0]],
                             "own": ln_ == p.link})
        fin = []
        if name in FINISH:
            ap, sr = P.arm_parts, (P.stop_round.get(name) if "stop_round" in P else None)
            cv = ap.get("hand_cavity") or {}
            hp = P.head_parts
            bv = P.shoulder_shelf.get("end_bevel") or {}
            vals = {"hand_chamfer": ap.hand_chamfer, "cv_wall": cv.get("wall", 0), "cv_floor": cv.get("floor", 0), "cv_skin": cv.get("skin", 0),
                    "ring_in": hp.ring.id - hp.ring_fit, "bevel": bv.get("deg", 0), "bevel_z": bv.get("contact_z", 0),
                    "skip": (sr or {}).get("skip", 0), "r": (sr or {}).get("r", 0), "kz": (sr or {}).get("keep_z", 0), "ky": (sr or {}).get("keep_y", 0)}
            fin = [t.format(**vals) for t in FINISH[name]]
        if p.solid_fn is not None and n_all:
            fin.append("'정지턱'·'가드' 줄의 형상은 빼는 형상을 모두 뺀 뒤에 붙인다(구멍과 홈이 이 덩어리를 지나지 않는다).")
        c0, sl = pchk[name], slicer[name]
        rec = {
            "name": name, "ko": ko(name).replace("왼쪽 ", "") if name.startswith("l_") else ko(name), "order": order,
            "link": p.link, "pair": name.startswith("l_"), "qty": 2 if name.startswith("l_") else 1,
            "lo": _r(lo), "hi": _r(hi), "datum": _r(L.origin), "datum_ko": (joint_ko(L.joint) + " 축 위 링크 원점") if L.joint else "로봇 원점",
            "axes": axes, "note": NOTE.get(name, p.note), "finish": fin, "features": feat, "views": project(solid, c),
            "print": {"up": c0["up"], "up_ko": UP_KO[c0["up"]], "size": _r(c0["size"], 1), "support_mm2": round(float(c0["support_mm2"]), 0),
                      "infill": int(sm.forearm_infill) if "forearm" in name else int(sm.infill), "time": sl["time"].rsplit(" ", 1)[0],
                      "minutes": _minutes(sl["time"]), "g": sl["slicer_g"]},
            "volume_cm3": round(solid.volume / 1000.0, 2),
            "screws": [{"spec": k, "n": v} for k, v in Counter(s.spec for s in by_part.get(name, [])).items()],
        }
        (data / "parts" / f"{name}.json").write_text(json.dumps(rec, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
        meshes[name] = mesh(solid)
        drawn.append({k: rec[k] for k in ("name", "ko", "order", "link", "pair", "qty", "lo", "hi", "print", "note")} |
                     {"n_add": len(feat["add"]), "n_cut": len(feat["cut"]), "nt": meshes[name]["nt"]})
        log(f"  도면 {name} 붙임 {len(feat['add'])} 뺌 {len(feat['cut'])} 선 {sum(len(v['v']) for v in rec['views'].values())}  {time.time() - t0:.0f}s")

    # ---- 서보 모델(구매 부품 치수) ----
    sv_solid = xl430.model(P)
    meshes["xl430"] = mesh(sv_solid)
    g = P.servo.geometry
    bb = sv_solid.bounding_box()
    servo_rec = {"name": "xl430", "ko": "서보 XL430 · XC430(같은 외형)", "lo": _r((bb.min.X, bb.min.Y, bb.min.Z)), "hi": _r((bb.max.X, bb.max.Y, bb.max.Z)),
                 "views": project(sv_solid, ((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2)),
                 "geometry": json.loads(json.dumps(g, default=float)), "body": _r(P.servo.body)}
    (data / "parts" / "xl430.json").write_text(json.dumps(servo_rec, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    from cad.assembly51 import _xm_solid
    xm = _xm_solid()
    if xm is not None:
        meshes["xm430"] = mesh(xm, 0.12, 0.45)

    # ---- 3D 장면: 부품 자리 ----
    inst = []
    for p in allp:
        if p.kind == "servo":
            j = p.name[: -len("_servo")]
            sv = mounts[j]
            x, z = np.asarray(sv.vec("x"), float), np.asarray(sv.vec("z"), float)
            y = np.cross(z, x)
            kind = sc.kind[j]
            inst.append({"name": p.name, "ko": ko(p.name), "kind": "servo", "link": p.link, "mesh": "xm430" if (kind == "XM430" and xm is not None) else "xl430",
                         "m": _r([*x, *y, *z, *sv.origin], 4), "model": kind, "joint": j, "g": p.mass})
            continue
        src = p.name
        mir = False
        if p.name.startswith("r_"):
            src, mir = "l_" + p.name[2:], True
        if src not in meshes:
            meshes[src] = mesh(byname[src].solid)
        lo, hi = meshes[src]["lo"], meshes[src]["hi"]
        if not p.printed:                                    # 자리 표에 쓰는 범위는 메시(곡면을 잘게 나눈 것)가 아니라 솔리드에서
            sb = byname[src].solid.bounding_box()
            lo, hi = _r((sb.min.X, sb.min.Y, sb.min.Z)), _r((sb.max.X, sb.max.Y, sb.max.Z))
        if mir:
            lo, hi = [lo[0], -hi[1], lo[2]], [hi[0], -lo[1], hi[2]]
        inst.append({"name": p.name, "ko": ko(p.name) if p.printed else MISC_KO.get(p.name, p.name), "kind": "print" if p.printed else p.kind,
                     "link": p.link, "mesh": src, "mirror": mir, "lo": lo, "hi": hi,
                     "g": slicer[src]["slicer_g"] if p.printed and src in slicer else p.mass,
                     **({} if p.printed else {"basis": MISC_BASIS.get(p.name, "")})})
    (data / "meshes.json").write_text(json.dumps(meshes, separators=(",", ":")), encoding="utf-8")
    log(f"  메시 {len(meshes)}개 삼각형 {sum(m['nt'] for m in meshes.values()):,}  {time.time() - t0:.0f}s")

    # ---- 전체 투영(정면·옆·위) ----
    whole = Compound(children=[sc.solid(n) for n in sc.parts if n not in SKIP and sc.parts[n].kind != "keepout"])
    wb = whole.bounding_box()
    wc = ((wb.min.X + wb.max.X) / 2, (wb.min.Y + wb.max.Y) / 2, (wb.min.Z + wb.max.Z) / 2)
    over = project(whole, wc, hidden=False)
    overview = {"lo": _r((wb.min.X, wb.min.Y, wb.min.Z)), "hi": _r((wb.max.X, wb.max.Y, wb.max.Z)), "views": {k: over[k] for k in ("front", "left", "top", "back")}}
    (data / "overview.json").write_text(json.dumps(overview, separators=(",", ":")), encoding="utf-8")
    log(f"  전체 투영 {sum(len(v['v']) for v in overview['views'].values())}선  {time.time() - t0:.0f}s")

    # ---- 관절·링크 ----
    rows = {r["joint"]: r for r in servo_rows(P)}
    joints = []
    for name, L in links.items():
        if not L.joint:
            continue
        r = rows[L.joint]
        sv = mounts[L.joint]
        joints.append({"joint": L.joint, "ko": joint_ko(L.joint), "id": IDS[L.joint], "link": name, "parent": L.parent, "o": _r(L.origin),
                       "a": "xyz"[[i for i, v in enumerate(L.axis) if v][0]], "range": [float(v) for v in L.range], "model": r["model"],
                       "branch": r["branch"], "reverse": bool(r["reverse"]), "mode": r["mode"], "min": r["min"], "max": r["max"],
                       "current": r["current"], "idler": bool(r["idler"]), "servo_o": _r(sv.origin), "servo_R": list(sv.R), "body_link": sv.link,
                       "horn_link": sv.horn_link})
    link_rows = [{"name": n, "parent": L.parent, "joint": L.joint, "o": _r(L.origin), "a": None if not L.axis else "xyz"[[i for i, v in enumerate(L.axis) if v][0]]}
                 for n, L in links.items()]

    # ---- 나사 ----
    screws = []
    for s in inv:
        screws.append({"part": s.part, "link": byname[s.part].link, "into": _into_ko(s.into), "key": _screw_key(s), "kind": s.kind, "spec": s.spec,
                       "a": s.axis, "out": int(s.out), "po": _r(s.p_open), "ps": _r(s.p_seat), "engage": _r(s.engage, 2), "note": s.note})
    spec_n = Counter(s.spec for s in inv)
    extras = Counter()
    for name, _lk, n, _g in fasteners.extras(P):
        extras[name] += n

    # ---- 조립 단계 ----
    chk_file = ROOT / "out" / "reports" / "stage51_assembly.json"
    chk = {}
    if chk_file.exists():
        chk = {r["id"]: r for r in json.loads(chk_file.read_text(encoding="utf-8"))["steps"]}
    C = json.loads((DOC / "check.json").read_text(encoding="utf-8"))
    invk = {}
    for s in inv:
        invk.setdefault(_screw_key(s), []).append(s)
    steps = []
    for sub, st, present, moving in _walk(sc, with_mirror=True):
        q = st.get("pose", {})
        d = None
        if st.get("travel"):
            if "groove" in st:
                d = groove_world(sc, st["groove"], q)
                if f"{st['groove']}_servo" in moving:
                    d = -d
            else:
                d = np.asarray(st["dir"], float)
            d = _r(d / np.linalg.norm(d), 4)
        keys = [" <- ".join(t.strip() for t in k.split("<-")) for k in st.get("screws", [])]
        src_id = st["id"]
        img = src_id if (DOC / "img" / f"step_{src_id}.png").exists() else None
        if img is None and "mirror_of" in sub:                       # 오른쪽 단계는 왼쪽 그림을 쓴다(거울)
            k = sub["steps"].index(st)
            left = next(x for x in sc_subs(sc) if x["id"] == sub["mirror_of"])["steps"][k]["id"]
            img = left if (DOC / "img" / f"step_{left}.png").exists() else None
        steps.append({
            "id": st["id"], "sub": sub["id"], "sub_title": sub["title"], "mirror": "mirror_of" in sub, "text": st["text"],
            "add": list(st.get("add", [])), "join": list(st.get("join", [])), "present": [n for n in present if n not in SKIP],
            "moving": [n for n in moving if n not in SKIP], "dir": d, "travel": float(st.get("travel", 0) or 0), "pose": q,
            "tool_pose": st.get("tool_pose"), "tool_poses": st.get("tool_poses"), "keys": keys,
            "screws": [{"spec": a, "n": b, "tool": c_} for a, b, c_ in _screw_table(P, st, invk, chk)],
            "extra": [{"name": a, "n": b} for a, b in (st.get("parts") or {}).items()], "img": img,
            "view": st.get("view", [1.0, 0.75, 0.6]), "min_free": (chk.get(st["id"]) or {}).get("min_free_mm"),
        })

    # ---- 출력 목록·케이블·허브 ----
    cab = []
    for r in cables.lengths(P):
        cab.append({"branch": r["branch"], "name": r["name"], "need": _r(r["need"], 1), "cut": float(cables.cut_length(P, r)), "joints": list(r["joints"])})
    H = hub_data()
    hb = P.torso_parts.hub_board
    F = robot.frames(P)
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=ROOT, capture_output=True, text=True).stdout.strip())
    tc = C.get("tool_classes", {})
    robot_json = {
        "meta": {"commit": commit + ("+수정" if dirty else ""), "date": time.strftime("%Y-%m-%d"), "spec": spec_version(), "params": str(P.version),
                 "name": str(P.project.name),
                 "non_servo_g": M["non_servo_g"], "non_servo_limit_g": M["non_servo_limit_g"], "total_r3_g": M["total_r3_g"],
                 "prints_g": M["prints_g"], "screws_n": len(inv), "steps_n": len(steps), "tool_classes": {TOOL_KO.get(k, k): v for k, v in tc.items()},
                 "problems": len(C.get("problems", []))},
        "sizes": {k: _r(v, 2) for k, v in S2["sizes"].items()},
        "frames": {k: _r(v, 3) for k, v in F.items() if isinstance(v, (int, float))},
        "bed": [float(v) for v in P.print.bed] if "bed" in P.print else None,
        "links": link_rows, "joints": joints, "parts": drawn, "inst": inst, "screws": screws,
        "screw_specs": [{"spec": k, "n": v} for k, v in spec_n.most_common()],
        "extras": [{"name": k, "n": v} for k, v in extras.items()],
        "steps": steps, "cables": cab,
        "hub": {"grid": float(hb.grid), "n": [int(v) for v in hb.n], "t": float(hb.t), "data": H},
        "poses": poses(P), "rules": [[a, (b if isinstance(b, str) else float(b)), c] for a, b, c in rules(P)],
        "images": images(),
        "doc": docs(),
    }
    (data / "robot.json").write_text(json.dumps(robot_json, ensure_ascii=False, separators=(",", ":"), default=float), encoding="utf-8")
    if (WEB / "index.html").exists():
        page = (WEB / "index.html").read_text(encoding="utf-8")
        (OUT / "index.html").write_text(page, encoding="utf-8")
        (OUT / "preview.html").write_text(SKELETON + page + "\n</body></html>\n", encoding="utf-8")     # 게시할 때 붙는 틀과 같은 틀(로컬 확인용)
    sizes = {p.name: p.stat().st_size for p in sorted(data.rglob("*.json"))}
    log(f"out/blueprint/data: {len(sizes)}개 {sum(sizes.values()) / 1e6:.2f} MB (meshes {sizes['meshes.json'] / 1e6:.2f} MB)  {time.time() - t0:.0f}s")
    return robot_json


def poses(P) -> list:
    """3D 화면의 자세 단추: params에 있는 자세(관절 이름 → 각 °)만 쓴다."""
    s21, s2, sd = P.stage21_poses, P.stage2_poses, P.safety.shutdown_pose
    out = [("영점(조립 기준)", {})]
    for name, src, key in (("걷기 기본", s21, "walk_base"), ("한 발 서기(오른발 디딤)", s21, "single_r"), ("쪼그려 앉기", s21, "squat_bal"),
                           ("가장 깊이 앉기", s21, "sit_deep"), ("끄기 자세", s21, "shutdown"), ("만세", s2, "arms_up"), ("안기", s2, "hug"),
                           ("팔 옆으로", s2, "arms_side")):
        if key in src:
            out.append((name, {k: float(v) for k, v in src[key].items() if isinstance(v, (int, float))}))
    if not any(n == "끄기 자세" for n, _ in out):
        out.append(("끄기 자세", {f"{s}_{j}": float(sd[j]) for s in "lr" for j in ("hip_pitch", "knee", "ankle_pitch")}))
    return [{"ko": a, "q": b} for a, b in out]


def rules(P) -> list:
    """부품을 그릴 때 되풀이해 쓰는 값(params frame·fasteners·print) — 이름, 값, 뜻."""
    fr, m3, f = P.frame, P.fasteners_m3, P.fasteners
    sg = fr.slide_groove
    return [
        ["서보 면에 붙는 판 두께", fr.plate, "frame.plate"], ["XM430 호환 혼·아이들러 판 두께(고관절 롤·무릎)", fr.plate_xm, "frame.plate_xm"],
        ["몸통 안 칸막이 두께", fr.rib, "frame.rib"], ["서로 도는 링크의 평행한 면 사이 틈", fr.gap, "frame.gap"],
        ["움직이지 않는 부품끼리 틈", fr.gap_static, "frame.gap_static"], ["도는 서보 끝 회전 반경 바깥 여유", fr.sweep_gap, "frame.sweep_gap"],
        ["혼·아이들러에 붙는 판의 둘레 반지름", fr.disc_r, "frame.disc_r"], ["혼·아이들러 나사 자리 두께", fr.horn_seat, "frame.horn_seat"],
        ["M2 통과 구멍(혼·아이들러, PCD 16 위 45° 간격)", fr.horn_hole_d, "frame.horn_hole_d"],
        ["M2.6 태핑·M2.5 통과 구멍(서보 몸체 옆면)", fr.frame_hole_d, "frame.frame_hole_d"], ["옆면 나사 자리 두께", fr.frame_seat, "frame.frame_seat"],
        ["혼 가운데 돌기가 지나는 구멍", fr.hub_hole_d, "frame.hub_hole_d"], ["아이들러 마개가 지나는 구멍", fr.cap_recess_d, "frame.cap_recess_d"],
        ["냄비머리 나사 머리 자리 지름", fr.cbore_d, "frame.cbore_d"], ["구멍 가운데 ~ 판 끝", fr.hole_margin, "frame.hole_margin"],
        ["끼움 홈 여유(돌기 높이에 더함)", sg.clearance, "frame.slide_groove.clearance"], ["케이블 틈 폭(아이들러 판)", sg.cable_slit.w, "frame.slide_groove.cable_slit.w"],
        ["M3 통과 구멍", m3.clear_d, "fasteners_m3.clear_d"], ["M3 열압입 인서트 구멍 · 깊이 · 보스 지름", f"{m3.insert.hole_d:g} · {m3.insert.length:g} · {m3.insert.boss_d:g}", "fasteners_m3.insert"],
        ["M2 열압입 인서트 구멍", f.m2_insert.hole_d, "fasteners.m2_insert.hole_d"],
        ["접시머리 M2 머리 지름 · 각", f"{f.m2_countersunk.head_d:g} · {f.m2_countersunk.angle:g}°", "fasteners.m2_countersunk"],
        ["꼭 맞는 끼움 여유", P.print.fit_clearance, "print.fit_clearance"], ["헐거운 끼움 여유", P.print.loose_clearance, "print.loose_clearance"],
    ]


def sc_subs(sc):
    from cad.assembly51 import load_steps
    return load_steps(sc)


if __name__ == "__main__":
    build()
    sys.exit(0)
