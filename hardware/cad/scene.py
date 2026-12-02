"""그림·여유 계산에 쓰는 장면 부품(단계 3.5 스켈레톤·3.6 머리·5-1 설명서).

- scene_parts: 폰을 그 크기(min·case·max)로 바꾸고 아래 받침(막대·패드)을 그 폰 아래 끝으로 올린 부품 목록 + 화면(그림만, 충돌 아님).
  본 모델(cad.assemblies.robot)은 설계 폰(가장 큰 대상 폰) 자리다.
- mjcf_model: 부품 목록 → 단계 2 MJCF(gen_mjcf2)로 만든 MuJoCo 모델.
- font: 그림 글자(Noto Sans CJK KR).
v1.11까지 cad/stage35.py(3.5·3.6 초안 v2, 승인 안 됨 — git 기록 159ab5a)에 있던 것을 덮개 없이 옮겼다.
"""
from __future__ import annotations

import mujoco

from cad.parts import head as hd
from cad.parts.prim import Part, Prim


def font(size):
    from PIL import ImageFont
    from matplotlib import font_manager
    fs = [f for f in font_manager.fontManager.ttflist if f.name == "Noto Sans CJK KR" and f.weight == 400]
    return ImageFont.truetype(fs[0].fname, size, index=1) if fs else ImageFont.load_default()


def shifted(p: Part, dz: float) -> Part:
    """부품을 z로 dz 옮긴 것(기본 형상·고체 모두)."""
    from build123d import Pos
    src = p
    return Part(p.name, p.link, [Prim(pr.kind, (pr.center[0], pr.center[1], pr.center[2] + dz), pr.size, pr.axis) for pr in p.add],
                p.cut, p.kind, p.printed, p.print_up, p.collide, p.mass, lambda: Pos(0, 0, dz) * src.solid, p.note, support_under=p.support_under)


def scene_parts(P, A, parts, which: str = "case") -> list:
    """폰을 which 크기로 바꾸고 아래 받침을 그 폰 아래 끝으로 올린 부품 + 화면(앞면 바로 앞 얇은 판, 그림만)."""
    from build123d import Box, Pos
    F, M = A["frames"], A["mounts"]
    L = hd.layout(P, F, M)
    dz = hd.rest_shift(P, which)
    out = []
    for p in parts:
        if p.name == "phone":
            out.append(hd.phone_part(P, F, L, which))
        elif p.name in ("head_rest", "head_rest_pads"):
            out.append(shifted(p, dz))
        else:
            out.append(p)
    l_, w_, t_ = hd.phone_mod.size(P, which)
    b = P.phone.screen_border
    x_f = L["x_pb"] + t_
    zc = L["z_pad"] + dz + w_ / 2
    eps = P.stop_fillet.eps
    screen = Pos(x_f + eps, 0.0, zc) * Box(eps, l_ - 2 * b, w_ - 2 * b)
    dot = [Prim.box((x_f, -1, zc - 1), (x_f + eps, 1, zc + 1))]
    return out + [Part("screen", "head", dot, kind="screen", printed=False, collide=False, mass=0.0, solid_fn=lambda: screen)]


def mjcf_model(P, A, parts, name: str = "scene"):
    from sim.scripts import gen_mjcf2 as g2
    ms = {p.name: A["masses"].get(p.name, 0.0) for p in parts}
    return mujoco.MjModel.from_xml_string(g2.to_xml(P, A["links"], parts, ms, name=name))
