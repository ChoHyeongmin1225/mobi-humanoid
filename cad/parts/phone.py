"""폰 외형 모델(SPEC v1.9 5장): 1호기 맨 폰(Galaxy S23 Ultra)과 MagSafe 케이스를 씌운 대상 폰 외곽.

폰 좌표계: 원점 = 폰 한가운데. 세로로 들고 화면을 볼 때 +X = 오른쪽 변, +Y = 윗변(앞 카메라 쪽),
+Z = 화면 바깥. 크기 [길이, 폭, 두께]는 which로 고른다:
- "s23": 맨 폰 phone.s23_ultra.size(모서리 s23_ultra.corner_radius, 단계 0 실측)
- "case": 1호기 + 케이스. 실측(phone.outline_with_case)이 TBD인 동안은 렌더 어림 phone.render_outline
- "max"·"min": 대상 폰 가장 큰·작은 외곽(phone.envelope_max·envelope_min) — 설계·충돌·숨김 확인
- "dummy": 더미 폰(dummy_phone.envelope = 가장 큰 대상 폰)
케이스 외곽의 모서리는 phone.case_corner_r(실측 전 어림), 더미 폰은 dummy_phone.corner_r.
"""
from __future__ import annotations

from build123d import Axis, Box, Location, Plane, fillet

from cad.params import is_tbd, load

# phone.mount 값 → 폰 좌표계를 로봇 머리 방향으로 돌리는 평면(원점은 단계 1·2에서 정한다)
#   landscape_buttons_up(v1.9) = landscape_rot90: 화면(+Z)이 로봇 앞(+x), 폰 윗변(+Y)이 로봇 오른쪽(-y, 마주 본 사람의 왼쪽),
#   폰 오른쪽 변(+X, S23 Ultra는 전원·볼륨)이 위(+z). SPEC 5장 '방향과 버튼'.
_LANDSCAPE = Plane(origin=(0, 0, 0), x_dir=(0, 0, 1), z_dir=(1, 0, 0))
_MOUNTS = {"landscape_rot90": _LANDSCAPE, "landscape_buttons_up": _LANDSCAPE}


def size(P=None, which: str = "s23") -> tuple:
    """[길이, 폭, 두께]."""
    P = P or load()
    ph = P.phone
    if which == "s23":
        return tuple(ph.s23_ultra.size)
    if which == "case":
        return tuple(ph.render_outline if is_tbd(ph.outline_with_case) else ph.outline_with_case)
    if which == "max":
        return tuple(ph.envelope_max)
    if which == "min":
        return tuple(ph.envelope_min)
    if which == "dummy":
        return tuple(P.dummy_phone.envelope)
    raise ValueError(f"phone.size which='{which}'")


def corner_r(P=None, which: str = "s23") -> float:
    P = P or load()
    if which == "s23":
        return P.phone.s23_ultra.corner_radius
    return P.dummy_phone.corner_r if which == "dummy" else P.phone.case_corner_r


def dims(P=None, which: str = "s23"):
    """(폭 X, 길이 Y, 두께 Z)."""
    length, width, thickness = size(P, which)
    return width, length, thickness


def is_envelope(P=None, which: str = "s23") -> bool:
    """모서리 반경이 아직 TBD라 각진 상자로 그리고 있으면 True."""
    return is_tbd(corner_r(P, which))


def envelope(P=None, which: str = "s23"):
    """폰 외형 솔리드(폰 좌표계). 모서리 반경을 모르면 각진 상자."""
    P = P or load()
    w, l, t = dims(P, which)
    body = Box(w, l, t)
    if not is_envelope(P, which):
        body = fillet(body.edges().filter_by(Axis.Z), corner_r(P, which))
    return body


def mount_location(P=None) -> Location:
    """폰 좌표계 → 로봇 머리 방향(회전만). 앞 카메라가 마주 본 사람의 왼쪽 끝에 온다."""
    P = P or load()
    try:
        return Location(_MOUNTS[P.phone.mount])
    except KeyError:
        raise ValueError(f"phone.mount '{P.phone.mount}'를 모릅니다 — cad/parts/phone.py _MOUNTS에 더합니다") from None


def phone(P=None, which: str = "s23"):
    """폰 모델(외형만)."""
    return envelope(P, which)
