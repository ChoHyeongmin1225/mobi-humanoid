"""출력용 STL과 조립 위치 STEP을 hardware/exports/에 내보낸다 — 코드를 돌리지 않고 바로 출력하거나 다른 CAD에서 열 수 있게
저장소에 넣어 두는 사본(2026-12-02 사용자 결정: 공개 저장소에 3D 파일도 넣는다).

    python -m cad.exports          # 약 1분 → hardware/exports/stl/ · step/ · README.md

STL은 출력 방향(베드에 닿는 면이 아래)으로 돌린 메시이고 메시 설정은 cad.stage2와 같다. STEP은 조립 위치(로봇 좌표, mm)
그대로의 고체다. 출력하는 부품만 넣는다 — 서보·보드·배터리·폰처럼 사서 쓰는 부품의 모양은 제조사 자료라서 넣지 않는다.
부품이나 params를 바꾸면 다시 돌린다(tests/test_exports.py가 이름 목록과 params 판을 대조한다).
"""
from __future__ import annotations

import time

from build123d import export_step

from cad import ROOT, render
from cad import checks2 as ck
from cad.assemblies import robot as rb
from cad.params import load

OUT = ROOT / "hardware" / "exports"
UP = {"+x": "앞(+x)", "-x": "뒤(−x)", "+y": "왼쪽(+y)", "-y": "오른쪽(−y)", "+z": "위(+z)", "-z": "아래(−z)"}


def printed(P, A=None) -> list:
    A = A or rb.assembly(P, cad_mass=True)
    return sorted((p for p in A["parts"] if p.printed), key=lambda p: p.name)


def readme(P, rows) -> str:
    L = [
        "# 바로 쓰는 3D 파일",
        "",
        f"출력하는 부품 {len(rows)}개의 STL과 STEP이다. 코드를 돌리지 않고 바로 출력하거나 다른 CAD에서 열어 볼 때 쓴다.",
        f"`python -m cad.exports`가 params v{P.version}에서 만들었다 — 부품이나 params를 바꾸면 다시 만든다.",
        "",
        "- `stl/` — 출력 방향으로 돌려 둔 메시(베드에 닿는 면이 아래, 단위 mm). 출력 설정·순서·서포트는 [출력 목록](../assembly/print_list.md).",
        "- `step/` — 조립 위치(로봇 좌표, 단위 mm) 그대로의 고체. 고쳐 쓸 때.",
        "- `l_`·`r_`로 시작하는 것은 좌·우 거울상이다 — 둘 다 출력한다.",
        "- 서보·보드·배터리·폰처럼 사서 쓰는 부품의 모양은 넣지 않았다(제조사 자료 — `python -m cad.vendor fetch`로 받는다).",
        "",
        "| 부품 | 출력할 때 위로 가는 쪽 | 베드 위 크기 mm (x × y × z) |",
        "| --- | --- | --- |",
    ]
    for name, up, x, y, z in rows:
        L.append(f"| `{name}` | {UP.get(up, up)} | {x:.1f} × {y:.1f} × {z:.1f} |")
    return "\n".join(L) + "\n"


def main():
    t0 = time.time()
    P = load()
    parts = printed(P)
    stl, step = OUT / "stl", OUT / "step"
    for d in (stl, step):
        d.mkdir(parents=True, exist_ok=True)
        for f in d.iterdir():                 # 지난번 사본 — 이름이 바뀐 부품이 남지 않게
            if f.suffix in (".stl", ".step"):
                f.unlink()
    rows = []
    for p in parts:
        s = ck.on_bed(p.solid, p.print_up)
        V, F = render.tessellate(s, P.stage2_checks.mesh_tol, P.stage2_checks.mesh_ang)
        render.write_stl(stl / f"{p.name}.stl", V, F)
        export_step(p.solid, str(step / f"{p.name}.step"))
        bb = s.bounding_box().size
        rows.append((p.name, p.print_up, bb.X, bb.Y, bb.Z))
        print(f"[{time.time() - t0:6.1f}s] {p.name}", flush=True)
    (OUT / "README.md").write_text(readme(P, rows), encoding="utf-8")
    print(f"[{time.time() - t0:6.1f}s] 끝 — {len(rows)}개 → {OUT.relative_to(ROOT)}", flush=True)


if __name__ == "__main__":
    main()
