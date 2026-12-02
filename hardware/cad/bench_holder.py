"""벤치 무릎 받침(SPEC v1.4 10장 '서보 벤치', 사용자 지시 3.3-5): 발열 시험 서보를 실제 무릎 브래킷처럼 잡는 출력물.

    python -m cad.bench_holder        # out/bench/knee_holder.stl·.step

- 정강이 무릎 상자처럼 서보 옆면(+x)과 먼 끝면(−y)에 판(frame.plate)을 대고 같은 나사 자리(XL·XM 겸용)로 고정한다.
  반대 옆면(−x)은 정강이 아랫판처럼 서보에서 띄운다. 혼 쪽(+z)은 비워 팔을 단다. 케이블 홈은 연다.
- 바이스는 손잡이만 문다. 금속 바이스로 서보 몸통을 직접 물면 열이 빠져 연속 한도가 높게 나온다.
- 출력: −z 면(손잡이·판 아래 끝)을 베드에(print_up +z). 판이 모두 서고 서포트가 없다.
"""
from __future__ import annotations

from cad import ROOT
from cad.params import load
from cad.parts.brackets import face_cuts
from cad.parts.prim import Part, Prim
from cad.parts.servo_mount import ServoMount, cable_cuts, dims

OUT = ROOT / "out" / "bench"


def holder(P=None) -> Part:
    P = P or load()
    sw, sl, sd, a, b = dims(P)
    pl, gap = P.frame.plate, P.bench_holder.bottom_gap
    hx, hy, hz = P.bench_holder.handle
    sv = ServoMount("bench_knee", "bench", None, (0.0, 0.0, 0.0), ("+x", "+y", "+z"))      # STEP 좌표 그대로
    x0 = -sw / 2 - gap - pl
    add = [
        Prim.box((sw / 2, -b - pl, -sd / 2), (sw / 2 + pl, a, sd / 2)),          # 옆판(+x, 나사)
        Prim.box((x0, -b - pl, -sd / 2), (sw / 2 + pl, -b, sd / 2)),             # 먼 끝판(−y, 나사)
        Prim.box((x0, -b - pl, -sd / 2), (-sw / 2 - gap, a, sd / 2)),            # 반대 옆판(−x, 띄움)
        Prim.box((sw / 2 + pl, -b - pl, -sd / 2), (sw / 2 + pl + hx, -b - pl + hy, -sd / 2 + hz)),   # 손잡이
    ]
    cut = face_cuts(P, sv, "+x", pl, xm=True) + face_cuts(P, sv, "-y", pl, xm=True) + cable_cuts(P, sv, pl + gap + pl)
    return Part("bench_knee_holder", "bench", add, cut, kind="bracket", print_up="+z",
                note="벤치 무릎 받침: 옆판·먼 끝판 나사, 반대 옆판 띄움, 손잡이를 바이스에")


def export(P=None):
    from build123d import export_step

    from cad import checks2 as ck
    from cad import render
    P = P or load()
    p = holder(P)
    OUT.mkdir(parents=True, exist_ok=True)
    s = ck.on_bed(p.solid, p.print_up)
    V, F = render.tessellate(s, P.stage2_checks.mesh_tol, P.stage2_checks.mesh_ang)
    render.write_stl(OUT / "knee_holder.stl", V, F)
    export_step(p.solid, str(OUT / "knee_holder.step"))
    bb = s.bounding_box()
    return {"stl": str((OUT / "knee_holder.stl").relative_to(ROOT)), "size_mm": [round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
            "volume_cm3": round(p.solid.volume / 1000, 2)}


if __name__ == "__main__":
    print(export())
