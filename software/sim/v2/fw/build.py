"""v2 펌웨어 코어(software/firmware/v2/core)를 PC용 공유 라이브러리로 빌드한다 → out/v2/fw/lib<이름>.so (g++).

    python -m sim.v2.fw.build                      # 코어 전체 → out/v2/fw/libfw2.so
    lib_path("scs", ["scs.cpp", "capi_scs.cpp"])   # 일부만(모듈 시험 — 이름을 달리해 서로 덮어쓰지 않는다)

소스 · 헤더가 더 새로우면 다시 빌드한다. 표준은 gnu++11(보드 쪽 컴파일러가 낮아도 넘어가게), 예외 · RTTI 없음, 경고는 오류.
"""
from __future__ import annotations

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
CORE = ROOT / "software" / "firmware" / "v2" / "core"
GEN = ROOT / "software" / "firmware" / "v2" / "gen"
OUT = ROOT / "out" / "v2" / "fw"
FLAGS = ["-O2", "-std=gnu++11", "-fPIC", "-shared", "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti", "-ffp-contract=off", "-DFW_DEV"]


def lib_path(name: str = "fw2", sources: list | None = None, force: bool = False) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    so = OUT / f"lib{name}.so"
    src = [CORE / s for s in sources] if sources else sorted(CORE.glob("*.cpp"))
    deps = src + sorted(CORE.glob("*.h")) + sorted(GEN.glob("*.h"))
    if force or not so.exists() or so.stat().st_mtime < max(p.stat().st_mtime for p in deps):
        tmp = OUT / f"lib{name}.so.tmp"
        r = subprocess.run(["g++", *FLAGS, "-o", str(tmp), *map(str, src)], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError("v2 펌웨어 코어 빌드 실패:\n" + r.stderr[-4000:])
        tmp.replace(so)
    return so


if __name__ == "__main__":
    print(lib_path(force=True))
