"""v2 펌웨어의 서보 표 헤더(software/firmware/v2/gen/servo_data.h)를 software/firmware/v2/servos.yaml에서 뽑는다.

    python -m sim.v2.fw.gen_servo                 # 헤더를 쓴다
    python -m sim.v2.fw.gen_servo --from-cad      # 방향 칸(out · body_on · dir)을 CAD 서보 자리에서 다시 구해 yaml과 견준다(다르면 종료 코드 1, yaml은 고치지 않는다)
    render(path)                                  # 헤더를 다른 자리에(시험이 임시 폴더에 만들어 저장소의 헤더와 대조)

행 순서는 gen/policy_data.h의 관절 열거(enum Joint) 순서다 — 펌웨어가 관절 색인 하나로 정책과 서보를 같이 쓰게.
헤더에 넣는 것: 가운데 · 걸음 크기 · 속도 눈금, 서보가 세는 방향의 가정(ccw_positive), 묶음마다의 P · D, 관절마다의 번호 · 부호(= dir × 가정) · 영점 · 범위(rad) · 묶음.
같은 yaml이면 글자 하나까지 같은 헤더가 나온다.
"""
from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np
import yaml

from sim.v2.fw.build import GEN, ROOT

YAML = ROOT / "software" / "firmware" / "v2" / "servos.yaml"
POLICY_H = GEN / "policy_data.h"
OUT = GEN / "servo_data.h"
HEAD = "// 생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen_servo`가 software/firmware/v2/servos.yaml에서 다시 만든다(tests/test_v2_fw_servo.py가 대조).\n"
AXES = "xyz"


def ff(x) -> str:
    """float32 값의 C 글자(끝에 f) — sim.v2.fw.gen.ff와 같은 꼴."""
    s = f"{float(np.float32(x)):.9g}"
    if not any(c in s for c in ".en"):
        s += ".0"
    return s + "f"


def load(path=YAML) -> dict:
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def joint_order(path=POLICY_H) -> list:
    """gen/policy_data.h의 enum Joint → 관절 이름(색인 순서)."""
    txt = Path(path).read_text(encoding="utf-8")
    body = re.search(r"enum Joint \{(.*?)\};", txt, re.S).group(1)
    pairs = [(int(i), n.lower()) for n, i in re.findall(r"J_(\w+)\s*=\s*(\d+)", body)]
    assert [i for i, _ in pairs] == list(range(len(pairs))), "관절 열거가 0부터 차례가 아니다"
    return [n for _, n in pairs]


def rows(Y: dict | None = None, order: list | None = None) -> list:
    """관절 열거 순서의 행(yaml 행에 부호 sign · 범위 rad lo · hi · 묶음 번호 gi를 더한 것)."""
    Y = Y or load()
    order = order or joint_order()
    by = {r["joint"]: r for r in Y["joints"]}
    assert sorted(by) == sorted(order) and len(by) == len(Y["joints"]), "servos.yaml의 관절이 정책의 관절과 다르다"
    ids = [r["id"] for r in Y["joints"]]
    assert len(set(ids)) == len(ids) and all(1 <= i <= 253 for i in ids), "서보 번호가 겹치거나 범위 밖"
    groups = list(Y["groups"])
    pol = 1 if Y["ccw_positive"] else -1
    out = []
    for j in order:
        r = dict(by[j])
        assert r["dir"] in (1, -1) and r["lo_deg"] < r["hi_deg"] and r["group"] in groups
        assert j in Y["groups"][r["group"]]["joints"], f"{j}: 묶음의 관절 목록과 group 칸이 다르다"
        r.update(sign=r["dir"] * pol, lo=math.radians(r["lo_deg"]), hi=math.radians(r["hi_deg"]), gi=groups.index(r["group"]))
        out.append(r)
    return out


def header(Y: dict | None = None) -> str:
    Y = Y or load()
    R = rows(Y)
    groups = list(Y["groups"].items())
    n = len(R)
    out = [HEAD,
           f"// 서보: {Y['servo']} — 실물 확인 전(verified: {str(Y['verified']).lower()})\n",
           "#pragma once\n#include <stdint.h>\n\n",
           f"#define SRV_NJ {n}                  // 관절 수 = 정책의 관절 열거(gen/policy_data.h enum Joint)와 같은 순서\n",
           f"#define SRV_CENTRE {int(Y['centre_steps'])}           // 관절 0의 서보 값(가운데 맞추기의 목표)\n",
           f"#define SRV_STEPS_PER_REV {int(Y['steps_per_rev'])}\n",
           f"#define SRV_RAD_PER_STEP {ff(2 * math.pi / Y['steps_per_rev'])}\n",
           f"#define SRV_SPEED_STEPS_PER_COUNT {int(Y['speed_steps_per_count'])}   // 현재 속도 1눈금 = 이만큼의 걸음/s\n",
           "// 서보가 세는 방향의 가정(servos.yaml ccw_positive): 1 = 값이 느는 쪽이 출력축 +z(혼 쪽에서 보아 반시계). 확인 전 —\n",
           "// 반대면 yaml에서 이 값 하나를 바꾸고 다시 만든다. 아래 표의 sign은 이 가정을 이미 곱한 값이다\n",
           f"#define SRV_CCW_POSITIVE {1 if Y['ccw_positive'] else 0}\n\n",
           "namespace fw2 {\n\n",
           "// 위치 제어 묶음: 서보 안의 P · D(레지스터 50 · 51)\n",
           "struct ServoGroup {\n  uint8_t kp, kd;\n};\n",
           f"#define SRV_NGROUPS {len(groups)}\n",
           "static const ServoGroup SRV_GROUPS[SRV_NGROUPS] = {\n"]
    out += [f"  {{{int(g['kp'])}, {int(g['kd'])}}},   // {gi} {name}\n" for gi, (name, g) in enumerate(groups)]
    out += ["};\n\n",
            "// 관절마다: 서보 값 = SRV_CENTRE + offset + sign × 관절 각 ÷ SRV_RAD_PER_STEP. 목표 각은 [lo, hi](rad)로 자른다\n",
            "struct ServoRow {\n  uint8_t id;\n  int8_t sign;     // dir × 가정(+1 / −1)\n  int16_t offset;  // 걸음\n  float lo, hi;    // rad\n  uint8_t group;   // SRV_GROUPS 색인\n};\n",
            "static const ServoRow SRV_TABLE[SRV_NJ] = {\n"]
    for k, r in enumerate(R):
        out.append(f"  {{{int(r['id'])}, {r['sign']}, {int(r['offset'])}, {ff(r['lo'])}, {ff(r['hi'])}, {r['gi']}}},   "
                   f"// {k} {r['joint']} (축 {r['axis']}, 혼 {'자식' if r['body_on'] == 'parent' else '부모'} 쪽, {r['lo_deg']:g}~{r['hi_deg']:g}°)\n")
    out += ["};\n\n}  // namespace fw2\n"]
    return "".join(out)


def render(path=OUT) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header().encode("utf-8"))
    return path


# ---------------------------------------------------------------- CAD에서 방향 구하기

def cad_directions() -> dict:
    """관절 → (out, body_on, dir) — CAD의 서보 자리(z_dir)와 서보 몸체가 붙은 링크에서. 오른쪽은 왼쪽의 거울상(y 부호를 바꿈)."""
    from cad.v2 import leg, torso, upper
    from cad.v2.params import load as load_params
    P = load_params()

    def z(fr):
        return np.round([fr.z_dir.X, fr.z_dir.Y, fr.z_dir.Z]).astype(int)

    frames, body_link = {}, {}
    for j, fr in {**leg.servo_frames(P), **upper.servo_frames(P)}.items():
        frames[j] = z(fr)
    for link, items in {**leg.link_solids(P), **upper.link_solids(P)}.items():
        for name, _s, kind in items:
            if kind == "servo":
                body_link[name[:-len("_servo")]] = link
    tf = torso.servo_frames(P)
    for side in ("l", "r"):
        frames[f"{side}_hip_yaw"] = z(tf[f"{side}_hip_yaw"])
        frames[f"{side}_shoulder_pitch"] = z(tf[f"{side}_shoulder"])
    frames["neck_pan"] = z(tf["neck_pan"])
    chains = [(leg.JOINTS, leg.LINKS), (upper.ARM_JOINTS, upper.ARM_LINKS), (upper.HEAD_JOINTS, upper.HEAD_LINKS)]
    parent = {j: links[i] for joints, links in chains for i, j in enumerate(joints)}
    axis = {**{j: a for j, (a, _p) in leg.joint_frames(P).items()}, **{j: a for j, (a, _p) in upper.joint_frames(P).items()}}
    out = {}
    for base, a in axis.items():
        link = body_link.get(base, "trunk")                       # 몸통 서보(요 · 어깨 피치 · 목 팬)는 몸통에
        body_on = "parent" if link == parent[base] else "child"
        sides = ("",) if base.startswith("neck") else ("l_", "r_")
        for s in sides:
            o = frames[f"l_{base}"] if f"l_{base}" in frames else frames[base]
            if s == "r_":
                o = frames[f"r_{base}"] if f"r_{base}" in frames else o * np.array([1, -1, 1])
            d = int(o[a]) * (1 if body_on == "parent" else -1)
            out[s + base] = ([int(x) for x in o], body_on, d, AXES[a])
    return out


def compare_cad(Y: dict | None = None) -> list:
    """yaml과 CAD가 다른 칸 → [(관절, 칸, yaml, CAD)]."""
    Y = Y or load()
    C = cad_directions()
    bad = []
    for r in Y["joints"]:
        o, b, d, a = C[r["joint"]]
        for key, want in (("out", o), ("body_on", b), ("dir", d), ("axis", a)):
            if r[key] != want:
                bad.append((r["joint"], key, r[key], want))
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from-cad", action="store_true", help="방향 칸을 CAD에서 다시 구해 yaml과 견준다")
    a = ap.parse_args()
    if a.from_cad:
        C = cad_directions()
        for j in joint_order():
            o, b, d, ax = C[j]
            print(f"{j:18s} 축 {ax}  out {o}  몸체 {b:6s}  dir {d:+d}")
        bad = compare_cad()
        for j, key, y, c in bad:
            print(f"다름: {j} {key}: yaml {y} · CAD {c}")
        print("yaml과 CAD가 같다" if not bad else f"{len(bad)}칸이 다르다 — servos.yaml을 고친다")
        sys.exit(1 if bad else 0)
    p = render()
    print(f"{p.relative_to(ROOT)}: {p.stat().st_size / 1000:.1f} kB")


if __name__ == "__main__":
    main()
