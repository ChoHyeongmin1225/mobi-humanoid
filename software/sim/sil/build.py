"""펌웨어 코어(firmware/core)를 PC용 공유 라이브러리로 빌드한다 → out/sil/libfw.so (g++). 소스·헤더가 더 새로우면 다시 빌드.

    python -m sim.sil.build
"""
from __future__ import annotations

import subprocess
from pathlib import Path

from cad import ROOT

CORE = ROOT / "software" / "firmware" / "core"
GEN = ROOT / "software" / "firmware" / "gen"
OUT = ROOT / "out" / "sil"
FLAGS = ["-O2", "-std=c++17", "-fPIC", "-shared", "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti", "-ffp-contract=off", "-DFW_DEV"]


def lib_path(force: bool = False) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    so = OUT / "libfw.so"
    src = sorted(CORE.glob("*.cpp"))
    deps = src + sorted(CORE.glob("*.h")) + sorted(GEN.glob("*.h"))
    if force or not so.exists() or so.stat().st_mtime < max(p.stat().st_mtime for p in deps):
        tmp = OUT / "libfw.so.tmp"
        r = subprocess.run(["g++", *FLAGS, "-o", str(tmp), *map(str, src)], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError("펌웨어 코어 빌드 실패:\n" + r.stderr[-4000:])
        tmp.replace(so)
    return so


if __name__ == "__main__":
    print(lib_path(force=True))
