"""단계 5-1: 조립 상태 가상 검사 — 조립 순서대로 넣을 때 걸리는 곳, 나사마다 공구가 닿는지(SPEC 11장 5-1).

모든 검사는 부품의 정밀 형상(build123d 솔리드 — 구멍·끼움 홈 포함)과 서보 모델(XL430·XC430 = params로 그린 모델, XM430 = 공식 STEP)로 한다.
- 자세: 관절 각(°)으로 링크를 돌려 놓는다(link_locs). 조립 단계는 docs/assembly/steps.yaml에 적는다(조립 설명서와 같은 원본).
- 넣기 검사(slide): 움직이는 묶음을 넣는 방향 반대로 travel만큼 뺀 자리에서 제자리까지 step 간격으로 옮기며, 이미 조립된 묶음과
  겹치는 부피가 tol(mm³)을 넘는 곳을 찾는다.
- 공구 검사(tool): 나사 머리 쪽으로 구멍 바깥 끝에서 곧은 원기둥(드라이버 축, tool.shaft_d)을 뻗어 그 단계에 있는 부품과 겹치는
  첫 자리까지의 길이를 잰다 — tool.straight 이상이면 보통 드라이버, tool.stubby 이상이면 짧은 드라이버, tool.offset 이상이면
  낮은 오프셋 라쳇·L렌치, 그보다 짧으면 닿지 않음.

    python -m cad.assembly51 explore [관절]   # 끼움 홈 방향·넣는 각 찾기(관절마다 걸리지 않는 각 목록)
    python -m cad.assembly51 check            # 단계 전체 검사 → out/reports/stage51_assembly.json
"""
from __future__ import annotations

import json
import math
import sys
from functools import lru_cache

import numpy as np
from build123d import Cylinder, Location, Plane, Pos, Rot, import_step

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage51_assembly.json"
SUMMARY = ROOT / "hardware" / "assembly" / "check.json"          # 검사 요약(커밋한다 — 테스트가 지금 형상·단계와 맞는지 본다)
STEPS = ROOT / "hardware" / "assembly" / "steps.yaml"
XM_STEP = ROOT / "vendor" / "robotis" / "XM430-W350.step"
TOL_MM3 = 0.5                      # 겹침으로 보는 부피(맞닿은 면의 수치 오차는 이보다 작다)


# ---------------------------------------------------------------- 자세

def joint_loc(L, q: float) -> Location:
    o = L.origin
    ax = [i for i, v in enumerate(L.axis) if v][0]
    ang = [0.0, 0.0, 0.0]
    ang[ax] = q
    return Pos(*o) * Rot(*ang) * Pos(*(-v for v in o))


def link_locs(P, q: dict | None = None) -> dict:
    """링크 이름 → 자세 q(관절 이름 → 각 °)에서의 Location. 영점 자세 좌표(base)에 곱해 쓴다."""
    from cad.assemblies import robot
    q = q or {}
    T = {}
    for name, L in robot.links(P).items():
        T[name] = Location() if L.parent is None else T[L.parent] * joint_loc(L, float(q.get(L.joint, 0.0)))
    return T


# ---------------------------------------------------------------- 형상

@lru_cache(maxsize=1)
def _xm_solid():
    """XM430 공식 STEP을 한 덩어리로(여러 솔리드가 겹친 묶음 그대로는 겹침 계산이 엉뚱한 조각을 낸다): 가장 큰 솔리드(몸체 + 혼 + 아이들러 +
    가운데 나사)에 나머지(커넥터 덩어리·모서리 기둥)를 합친다."""
    if not XM_STEP.exists():
        return None
    sol = sorted(import_step(str(XM_STEP)).solids(), key=lambda q: -q.volume)
    out = sol[0]
    for q in sol[1:]:
        out = out + q
    return out


@lru_cache(maxsize=1)
def _xm_solid_nobolt():
    """혼 가운데 나사(WB M2.5×6)를 아직 조이지 않은 XM430: 혼 돌기 위(혼 면 + slide_groove.xm_hub_h)로 나온 나사 머리를 잘라 낸다."""
    P = load()
    xm = P.servo_xm430.horn
    z0 = xm.face_z + P.frame.slide_groove.xm_hub_h
    h = xm.screw_top_z - z0 + 1.0
    return _xm_solid() - Pos(0, 0, z0 + h / 2) * Cylinder(xm.hub_d / 2 + 1.0, h)


def servo_solid(P, sv, kind: str, bolt: bool = True):
    """서보(몸체 + 혼 + 아이들러) 솔리드, base 영점 자리. XM430은 공식 STEP(있을 때), 나머지는 params 모델.
    bolt=False면 XM430 혼 가운데 나사 머리를 뺀 모양(요 링크를 끼운 뒤에 조이는 나사)."""
    from cad.parts import xl430
    loc = Location(Plane(origin=sv.origin, x_dir=tuple(sv.vec("x")), z_dir=tuple(sv.vec("z"))))
    if kind == "XM430" and _xm_solid() is not None:
        return loc * (_xm_solid() if bolt else _xm_solid_nobolt())
    return loc * xl430.model(P)


class Scene:
    """부품 이름 → (링크, 영점 자리 솔리드). 서보는 '<관절>_servo'."""

    def __init__(self, P=None):
        from cad.assemblies import robot
        from cad.fasteners import servo_kind
        self.P = P or load()
        self.links = robot.links(self.P)
        self.mounts = robot.all_mounts(self.P)
        self.parts = {}
        for p in robot.part_list(self.P):
            if p.kind in ("horn", "keepout", "pad", "magnet"):
                continue
            self.parts[p.name] = p
        self._solid = {}
        self.kind = {j: servo_kind(self.P, j) for j in self.mounts}
        self.no_bolt = False                               # True인 동안 XM430은 혼 가운데 나사를 조이기 전 모양

    def link(self, name: str) -> str:
        return self.parts[name].link

    def solid(self, name: str):
        key = (name, self.no_bolt and self.parts[name].kind == "servo")
        if key not in self._solid:
            p = self.parts[name]
            if p.kind == "servo":
                j = name[: -len("_servo")]
                self._solid[key] = servo_solid(self.P, self.mounts[j], self.kind[j], bolt=not key[1])
            else:
                self._solid[key] = p.solid
        return self._solid[key]

    def placed(self, name: str, T: dict, shift=None):
        s = T[self.link(name)] * self.solid(name)
        return Pos(*shift) * s if shift is not None else s


def _bb(s):
    b = s.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)


def _bb_hit(a, b, pad=0.0) -> bool:
    return all(a[i] - pad <= b[i + 3] and b[i] - pad <= a[i + 3] for i in range(3))


def common_volume(a, b) -> float:
    """두 형상이 겹치는 부피. 여러 솔리드 묶음은 솔리드 쌍마다 따로 센다(묶음째 겹침 계산은 엉뚱한 조각을 낼 수 있다)."""
    sa, sb = a.solids(), b.solids()
    if len(sa) > 1 or len(sb) > 1:
        return sum(common_volume(x, y) for x in sa for y in sb)
    c = a & b
    if c is None:
        return 0.0
    try:
        return float(c.volume)
    except Exception:                                   # 빈 결과
        return 0.0


def clashes(A: dict, B: dict, tol=TOL_MM3) -> list:
    """두 묶음(이름 → 솔리드) 사이 겹침 [(a, b, 부피)]."""
    out = []
    bbB = {n: _bb(s) for n, s in B.items()}
    for na, sa in A.items():
        ba = _bb(sa)
        for nb, sb in B.items():
            if not _bb_hit(ba, bbB[nb]):
                continue
            v = common_volume(sa, sb)
            if v > tol:
                out.append((na, nb, round(v, 2)))
    return out


# ---------------------------------------------------------------- 넣기 검사

def slide(sc: Scene, fixed: list, moving: list, q: dict, direction, travel: float, step: float = 1.0, tol=TOL_MM3) -> list:
    """moving 묶음을 direction(base 좌표, 자세 q에서) 반대로 travel만큼 뺀 자리에서 제자리까지 옮기며 fixed와 겹치는 곳.
    돌려주는 값: [(남은 거리, a, b, 부피)] — 비면 걸리지 않음."""
    T = link_locs(sc.P, q)
    d = np.asarray(direction, float)
    d = d / np.linalg.norm(d)
    F = {n: sc.placed(n, T) for n in fixed}
    bad = []
    n = int(math.ceil(travel / step))
    for i in range(n, -1, -1):
        s = travel * i / n
        M = {m: sc.placed(m, T, tuple(-s * d)) for m in moving}
        for a, b, v in clashes(M, F, tol):
            bad.append((round(s, 2), a, b, v))
    return bad


def groove_world(sc: Scene, joint: str, q: dict):
    """관절 joint의 끼움 홈 방향(혼 링크에 붙은 벡터)을 자세 q의 base 좌표로."""
    P = sc.P
    left = joint if not joint.startswith("r_") else "l_" + joint[2:]
    u = np.asarray(P.frame.slide_groove.dir[left], float)
    if joint.startswith("r_"):
        u = u * np.array([1.0, -1.0, 1.0])
    u = u / np.linalg.norm(u)
    T = link_locs(P, q)
    horn_link = sc.mounts[joint].horn_link
    o = T[horn_link] * Pos(0, 0, 0)
    p = T[horn_link] * Pos(*u)
    a, b = np.array(tuple(o.position)), np.array(tuple(p.position))
    return b - a


# ---------------------------------------------------------------- 공구 검사

HEAD_D = {"disc": 3.9, "frame": 4.6, "frame_csk": 5.3, "m3": 5.8}     # 나사 머리가 지나는 길 지름(머리 지름 + 0.1): 접시 M2 3.8, 냄비 M2.6 4.5, 접시 M2.5·M2.6 5.2, M3 5.6~5.7
HEAD_ZONE = 6.0                                                        # 구멍 바깥 끝에서 이 길이까지는 머리 지름으로 본다


def _first_hit(sc: Scene, T: dict, present: list, link: str, screw, d: float, length: float) -> tuple:
    k = "xyz".index(screw.axis)
    rot = {"x": Rot(0, 90, 0), "y": Rot(-90, 0, 0), "z": Rot(0, 0, 0)}[screw.axis]
    c = list(screw.p_open)
    c[k] += screw.out * (length / 2 + 0.05)
    cyl = T[link] * (Pos(*c) * rot * Cylinder(d / 2, length))
    bc = _bb(cyl)
    base = np.array(tuple((T[link] * Pos(*screw.p_open)).position))
    tip = np.array(tuple((T[link] * Pos(*c)).position))
    axis = (tip - base) / np.linalg.norm(tip - base)
    best, who = length, None
    for n in present:
        s = sc.placed(n, T)
        if not _bb_hit(bc, _bb(s)):
            continue
        for so in s.solids():
            com = cyl & so
            if com is None:
                continue
            try:
                if com.volume <= 0.05:
                    continue
            except Exception:
                continue
            b = com.bounding_box()
            corners = [np.array((x, y, z)) for x in (b.min.X, b.max.X) for y in (b.min.Y, b.max.Y) for z in (b.min.Z, b.max.Z)]
            dist = max(min(float(np.dot(p - base, axis)) for p in corners), 0.0)   # 겹친 곳을 싸는 상자의 가장 가까운 모서리(짧게 잡는 쪽)
            if dist < best:
                best, who = dist, n
    return best, who


def tool_free_length(sc: Scene, present: list, q: dict, screw, shaft_d: float, reach: float) -> tuple:
    """나사 screw의 구멍 바깥 끝에서 머리 방향으로 곧은 길이 처음 막히는 곳까지의 길이와 막는 부품.
    바깥 끝에서 HEAD_ZONE까지는 나사 머리 지름(머리가 지나가야 한다), 그 뒤는 드라이버 축 지름 shaft_d로 본다."""
    T = link_locs(sc.P, q)
    link = sc.link(screw.part)
    kind = "frame_csk" if screw.kind == "frame" and "접시" in screw.spec else screw.kind
    h, who = _first_hit(sc, T, present, link, screw, max(HEAD_D[kind], shaft_d), HEAD_ZONE)
    if who is not None:
        return round(h, 1), who
    best, who = _first_hit(sc, T, present, link, screw, shaft_d, reach)
    return round(best, 1), who


def tool_class(P, free: float) -> str:
    t = P.assembly.tool
    if free >= t.straight:
        return "보통"
    if free >= t.stubby:
        return "짧은"
    if free >= t.offset:
        return "오프셋"
    return "안 닿음"


# ---------------------------------------------------------------- 커넥터 공간

def keepout_clashes(sc: Scene | None = None) -> list:
    """다 조립한 영점 자세에서 커넥터 금지 공간(짝 플러그 + 케이블 굽힘 — OpenCR 4곳, 전원 보드 포트)이 다른 부품과 겹치는 곳 [(금지 공간, 부품, 부피)].
    금지 공간끼리, 그리고 그 커넥터가 달린 기판 자체는 뺀다. 비면 '커넥터를 꽂을 자리가 비어 있다'."""
    from cad.assemblies import robot
    from cad.parts.prim import union
    sc = sc or Scene()
    T = link_locs(sc.P, {})
    keep = {p.name: union(q.solid() for q in p.add) for p in robot.part_list(sc.P) if p.kind == "keepout"}
    own = {"keepout_hub_ports": {"power_hub", "electronics_misc"}, "keepout_switch_wires": {"switch_module"}}
    others = {n: sc.placed(n, T) for n, p in sc.parts.items() if n not in ("opencr", "phone")}
    out = []
    for kn, ks in keep.items():
        for a, b, v in clashes({kn: ks}, {n: s for n, s in others.items() if n not in own.get(kn, set())}):
            out.append((a, b, v))
    return out


# ---------------------------------------------------------------- 끼움 홈 방향 찾기

def joint_sets(sc: Scene, joint: str) -> tuple:
    """관절 하나의 넣기 검사 묶음: (고정 = 서보 + 몸체 링크 부품과 그 링크의 다른 서보, 움직임 = 혼 링크 부품과 그 링크의 서보)."""
    sv = sc.mounts[joint]

    def on(link):
        return [n for n, p in sc.parts.items() if p.link == link and p.kind not in ("phone", "pcb", "battery")]
    return on(sv.link), on(sv.horn_link)


def explore(joints=None, step_deg=5.0):
    sc = Scene()
    P = sc.P
    res = {}
    names = joints or [j for j in P.frame.slide_groove.dir]
    for j in names:
        sv = sc.mounts[j]
        fixed, moving = joint_sets(sc, j)
        lo, hi = P.joint_ranges[j]
        travel = P.frame.disc_r + P.frame.slide_groove.reach + 1.0
        ok = []
        for th in np.arange(lo, hi + 1e-9, step_deg):
            q = {j: float(th)}
            d = groove_world(sc, j, q)
            bad = slide(sc, fixed, moving, q, d, travel, step=travel / 4)
            if not bad:
                bad = slide(sc, fixed, moving, q, d, travel, step=1.0)
            if not bad:
                ok.append(float(th))
            else:
                worst = max(bad, key=lambda b: b[3])
                print(f"  {j} {th:6.1f}°  걸림 {len(bad)}곳, 가장 큰 겹침 {worst}")
        res[j] = ok
        print(f"{j}: 홈 {tuple(P.frame.slide_groove.dir[j])} — 걸리지 않는 각 {ok}")
    return res


# ---------------------------------------------------------------- 단계 파일

def _mirror_name(n: str) -> str:
    return "r_" + n[2:] if n.startswith("l_") else n


def _mirror_pose(sc: Scene, q: dict) -> dict:
    """왼쪽 자세 → 오른쪽 거울 자세: y축 관절은 그대로, x·z축 관절은 부호를 바꾼다."""
    out = {}
    for j, v in (q or {}).items():
        L = next(L for L in sc.links.values() if L.joint == j)
        out[_mirror_name(j)] = float(v) if L.axis[1] else -float(v)
    return out


def _mirror_step(sc: Scene, st: dict) -> dict:
    m = dict(st)
    m["id"] = st["id"].replace("L", "R", 1) if st["id"].startswith("L") else st["id"] + "r"
    for k in ("add", "move", "also_fixed"):
        if k in st:
            m[k] = [_mirror_name(n) for n in st[k]]
    if "join" in st:
        m["join"] = [_mirror_sub(n) for n in st["join"]]
    if "groove" in st:
        m["groove"] = _mirror_name(st["groove"])
    if "dir" in st:
        x, y, z = st["dir"]
        m["dir"] = [x, -y, z]
    for k in ("pose", "tool_pose"):
        if k in st:
            m[k] = _mirror_pose(sc, st[k])
    if "screws" in st:
        m["screws"] = [_mirror_key(s) for s in st["screws"]]
    if "tool_poses" in st:
        m["tool_poses"] = {_mirror_key(k): _mirror_pose(sc, v) for k, v in st["tool_poses"].items()}
    return m


def _mirror_key(key: str) -> str:
    """나사 묶음 이름의 거울: 부품·관절 이름 l_ → r_, 서보 면 이름은 STEP x가 뒤집히므로 +x ↔ -x(cad/parts/servo_mount.mirrored)."""
    a, b = (t.strip() for t in key.split("<-"))
    b = " ".join(_mirror_name(w) for w in b.split(" "))
    if b.endswith(" +x"):
        b = b[:-2] + "-x"
    elif b.endswith(" -x"):
        b = b[:-2] + "+x"
    return f"{_mirror_name(a)} <- {b}"


def _mirror_sub(i: str) -> str:
    return i[:-2] + "_R" if i.endswith("_L") else i


def load_steps(sc: Scene) -> list:
    """steps.yaml → 하위 조립 목록(왼쪽 것은 오른쪽 거울을 뒤에 붙인다). 하위 조립 = {id, title, steps[]}."""
    import yaml
    doc = yaml.safe_load(STEPS.read_text(encoding="utf-8"))
    subs = []
    for sub in doc["subs"]:
        subs.append(sub)
        if sub["id"].endswith("_L") and sub.get("mirror", True):
            subs.append({"id": _mirror_sub(sub["id"]), "title": sub["title"].replace("왼쪽", "오른쪽"), "mirror_of": sub["id"],
                         "steps": [_mirror_step(sc, st) for st in sub["steps"]]})
    return subs


def _screw_key(s) -> str:
    return f"{s.part} <- {s.into}"


def fingerprint(P=None) -> str:
    """조립 검사가 본 것의 지문: 조립 단계 파일 + 모든 부품의 붙이는·빼는 형상 + 나사 목록. 형상이나 단계가 바뀌면 달라진다."""
    import hashlib
    from dataclasses import asdict
    from cad.assemblies import robot
    from cad.fasteners import inventory
    P = P or load()
    h = hashlib.sha256()
    h.update(STEPS.read_bytes())
    for p in robot.part_list(P):
        h.update(repr((p.name, p.link, [(a.kind, a.center, a.size, a.axis, a.u) for a in p.add],
                       [(c.kind, c.center, c.size, c.axis, c.u) for c in p.cut])).encode())
    for sc in sorted(inventory(P), key=lambda x: (x.part, x.into, x.p_open)):
        h.update(repr(sorted(asdict(sc).items())).encode())
    return h.hexdigest()


def check(log=print) -> dict:
    from cad.fasteners import inventory
    sc = Scene()
    P = sc.P
    tool = P.assembly.tool
    subs = load_steps(sc)
    inv = {}
    for s in inventory(P):
        inv.setdefault(_screw_key(s), []).append(s)
    used = set()
    members = {}                                             # 하위 조립 id → 부품 집합
    out = {"steps": [], "problems": []}
    for sub in subs:
        present = set()
        for st in sub["steps"]:
            before = set(present)
            new = list(st.get("add", []))
            for j in st.get("join", []):
                new += sorted(members[j])
            moving = list(st.get("move", new))
            fixed = sorted((before | set(new) | set(st.get("also_fixed", []))) - set(moving))
            rec = {"sub": sub["id"], "id": st["id"], "slide": [], "screws": []}
            q = st.get("pose", {})
            sc.no_bolt = bool(st.get("xm_bolt_after", False))   # 이 단계에서 넣은 뒤에 혼 가운데 나사를 조인다
            if st.get("travel") and fixed:
                if "groove" in st:
                    d = groove_world(sc, st["groove"], q)
                    if f"{st['groove']}_servo" in moving:     # 서보 쪽이 움직이면 홈 입구에서 축으로 들어오므로 방향이 반대
                        d = -d
                else:
                    d = np.asarray(st["dir"], float)
                bad = slide(sc, fixed, moving, q, d, float(st["travel"]), step=float(st.get("step", 1.0)))
                rec["slide"] = bad
                if bad:
                    out["problems"].append(f"{st['id']}: 넣을 때 걸림 {len(bad)}곳 — 가장 큰 겹침 {max(bad, key=lambda b: b[3])}")
            else:                                             # 넣는 길을 따지지 않는 단계: 제자리 겹침만
                T = link_locs(P, q)
                bad = clashes({m: sc.placed(m, T) for m in moving}, {f: sc.placed(f, T) for f in fixed}) if fixed else []
                rec["slide"] = [(0.0, a, b, v) for a, b, v in bad]
                if bad:
                    out["problems"].append(f"{st['id']}: 제자리에서 겹침 {bad}")
            present = before | set(new)
            sc.no_bolt = False
            for key in st.get("screws", []):
                key = " <- ".join(t.strip() for t in key.split("<-"))
                if key not in inv:
                    out["problems"].append(f"{st['id']}: 나사 목록에 없는 이름 '{key}'")
                    continue
                if key in used:
                    out["problems"].append(f"{st['id']}: 나사 '{key}'를 두 번 조임")
                used.add(key)
                tq = st.get("tool_poses", {}).get(key, st.get("tool_pose", q))
                for s in inv[key]:
                    free, who = tool_free_length(sc, sorted(present), tq, s, tool.shaft_d, tool.reach)
                    cls = tool_class(P, free)
                    rec["screws"].append({"key": key, "spec": s.spec, "axis": ("+" if s.out > 0 else "-") + s.axis, "free": free, "by": who, "class": cls,
                                          "p": [round(v, 2) for v in s.p_open]})
                    if cls == "안 닿음":
                        out["problems"].append(f"{st['id']}: 공구가 닿지 않음 '{key}' (머리 위 {free} mm에서 {who})")
            out["steps"].append(rec)
            n_s = len(rec["screws"])
            worst = min((r["free"] for r in rec["screws"]), default=None)
            log(f"{st['id']:8s} 넣기 걸림 {len(rec['slide'])}  나사 {n_s}" + (f"  공구 길 최소 {worst} mm" if n_s else ""))
        members[sub["id"]] = present
    missing = sorted(set(inv) - used)
    out["unassigned"] = {k: len(inv[k]) for k in missing}
    if missing:
        out["problems"].append(f"조립 단계에 넣지 않은 나사 묶음 {len(missing)}개: {missing[:6]}…")
    cls = {}
    for r in out["steps"]:
        for x in r["screws"]:
            cls[x["class"]] = cls.get(x["class"], 0) + 1
    out["tool_classes"] = cls
    out["keepout_clashes"] = keepout_clashes(sc)
    for kc in out["keepout_clashes"]:
        out["problems"].append(f"커넥터 금지 공간이 막힘 {kc}")
    out["fingerprint"] = fingerprint(P)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    summ = {"fingerprint": out["fingerprint"], "problems": out["problems"], "tool_classes": cls, "unassigned": out["unassigned"],
            "keepout_clashes": out["keepout_clashes"],
            "steps": [{"id": r["id"], "sub": r["sub"], "clash": len(r["slide"]), "screws": len(r["screws"]),
                       "min_free_mm": min((x["free"] for x in r["screws"]), default=None),
                       "offset": sorted({x["key"] for x in r["screws"] if x["class"] != "보통"})} for r in out["steps"]]}
    SUMMARY.write_text(json.dumps(summ, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    log(f"공구 분류 {cls}")
    for pr in out["problems"]:
        log("문제: " + pr)
    return out


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "check"
    if cmd == "explore":
        explore(sys.argv[2:] or None)
    else:
        r = check()
        sys.exit(1 if r["problems"] else 0)
