"""Galaxy S23 Ultra 외형 모델(맨 폰).

폰 좌표계: 원점 = 폰 한가운데. 세로로 들고 화면을 볼 때 +X = 오른쪽 변, +Y = 윗변(앞 카메라 쪽),
+Z = 화면 바깥. 크기는 params phone.size = [세로 길이, 가로 폭, 두께].

모서리는 phone.corner_radius(실측 1.5~2.0 중 작은 값)로 둥글린다. TBD이면 각진 상자(실제 폰을 감싸는
바깥 모양)를 돌려준다. 카메라 섬(phone.camera)과 오른쪽 끝 구멍(phone.right_end)은 머리 트레이를 그릴 때
(단계 2) 쓴다. 카메라 섬의 가장자리 기준 위치는 TBD라 뒤판 가운데를 크게 비운다(SPEC 5장).
"""
from __future__ import annotations

from build123d import Axis, Box, Location, Plane, fillet

from cad.params import is_tbd, load

# phone.mount 값 → 폰 좌표계를 로봇 머리 방향으로 돌리는 평면(원점은 단계 1·2에서 정한다)
#   landscape_rot90: 화면(+Z)이 로봇 앞(+x), 폰 윗변(+Y)이 로봇 오른쪽(-y, 마주 본 사람의 왼쪽),
#                    폰 오른쪽 변(+X)이 위(+z). SPEC 5장 '폰 방향'.
_MOUNTS = {
    "landscape_rot90": Plane(origin=(0, 0, 0), x_dir=(0, 0, 1), z_dir=(1, 0, 0)),
}


def dims(P=None):
    """(폭 X, 길이 Y, 두께 Z)."""
    P = P or load()
    length, width, thickness = P.phone.size
    return width, length, thickness


def is_envelope(P=None) -> bool:
    """모서리 반경이 아직 TBD라 각진 상자로 그리고 있으면 True."""
    P = P or load()
    return is_tbd(P.phone.corner_radius)


def envelope(P=None):
    """폰 외형 솔리드(폰 좌표계). 모서리 반경을 모르면 각진 상자."""
    P = P or load()
    w, l, t = dims(P)
    body = Box(w, l, t)
    if not is_envelope(P):
        body = fillet(body.edges().filter_by(Axis.Z), P.phone.corner_radius)
    return body


def mount_location(P=None) -> Location:
    """폰 좌표계 → 로봇 머리 방향(회전만). 앞 카메라가 마주 본 사람의 왼쪽 끝에 온다."""
    P = P or load()
    try:
        return Location(_MOUNTS[P.phone.mount])
    except KeyError:
        raise ValueError(f"phone.mount '{P.phone.mount}'를 모릅니다 — cad/parts/phone.py _MOUNTS에 더합니다") from None


def phone(P=None):
    """폰 모델(지금은 외형만)."""
    return envelope(P)
