"""Ready-to-use 3D files in hardware/exports/ — print or open the parts without running any code
(2026-12-02 user decision: the public repository carries the 3D files too).

    python -m cad.exports          # about 1.5 min → hardware/exports/stl/ · step/ · mobi_assembly.stl · README.md

The part STLs are turned to their print orientation (the face on the bed is down) with the mesh settings of cad.stage2;
the part STEPs are solids at their place in the assembly (robot coordinates, mm). mobi_assembly.stl is the whole robot at
the zero pose, standing on the floor, for GitHub's 3D viewer (under its 10 MB limit): printed parts from the CAD, servos,
horns and the phone as the plain boxes and cylinders of the simulation model — the detailed shapes of bought parts are
their makers' data and are not redistributed. Rerun after changing parts or params (tests/test_exports.py compares the
part list and the params version).
"""
from __future__ import annotations

import re
import tempfile
import time
from pathlib import Path

import numpy as np
from build123d import export_step

from cad import ROOT, render
from cad import checks2 as ck
from cad.assemblies import robot as rb
from cad.params import load

OUT = ROOT / "hardware" / "exports"
ASSEMBLY = OUT / "mobi_assembly.stl"
ASM_TOL, ASM_ANG = 0.5, 0.5          # assembly mesh: coarser than the part STLs so the whole robot stays well under 10 MB
ASM_CYL_SEGMENTS = 24
UP = {"+x": "front (+x)", "-x": "back (−x)", "+y": "left (+y)", "-y": "right (−y)", "+z": "top (+z)", "-z": "bottom (−z)"}


def _same_step(a: Path, b: Path) -> bool:
    """Same STEP apart from the export time in the header."""
    def body(p):
        return re.sub(r"FILE_NAME\('([^']*)','[^']*'", r"FILE_NAME('\1',''", p.read_text(encoding="utf-8", errors="replace"))
    return a.exists() and b.exists() and body(a) == body(b)


def printed(P, A=None) -> list:
    A = A or rb.assembly(P, cad_mass=True)
    return sorted((p for p in A["parts"] if p.printed), key=lambda p: p.name)


def assembly_stl(parts, path=ASSEMBLY) -> int:
    """Whole robot at the zero pose: the printed parts' CAD + the bought parts as simulation primitives."""
    import mujoco
    from OCP.BRepTools import BRepTools
    from cad import readme_media as rm
    m = mujoco.MjModel.from_xml_path(str(rm.MJCF))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    R, x = d.xmat[b].reshape(3, 3), d.xpos[b] * 1000.0          # robot coordinates (CAD) → standing on the floor
    Vs, Fs, n = [], [], 0
    for p in parts:
        BRepTools.Clean_s(p.solid.wrapped)                      # drop the finer mesh of the part STL so ASM_TOL applies
        V, F = render.tessellate(p.solid, ASM_TOL, ASM_ANG)
        Vs.append(V @ R.T + x)
        Fs.append(F + n)
        n += len(V)
    V, F = rm.preview_mesh(0.0, ASM_CYL_SEGMENTS, skip=frozenset(p.name for p in parts))
    Vs.append(V)
    Fs.append(F + n)
    render.write_stl(path, np.vstack(Vs), np.vstack(Fs))
    return int(sum(len(f) for f in Fs))


def readme(P, rows, n_asm: int) -> str:
    L = [
        "# Ready-to-use 3D files",
        "",
        f"STL and STEP files for the {len(rows)} printed parts, and the whole robot as one STL — print them or open them in",
        f"another CAD tool without running any code. Made by `python -m cad.exports` from params v{P.version};",
        "rerun it after changing parts or params.",
        "",
        f"- [`mobi_assembly.stl`](mobi_assembly.stl) — the whole robot at its zero pose ({n_asm:,} triangles, mm). GitHub shows it as",
        "  an interactive 3D model. Printed parts come from the CAD; servos, horns and the phone are plain boxes and cylinders",
        "  (the detailed shapes of bought parts belong to their makers).",
        "- `stl/` — each printed part turned to its print orientation (the face that sits on the bed is down, mm).",
        "  Settings, order and supports: [print list](../assembly/print_list.md) (in Korean).",
        "- `step/` — each printed part as a solid at its place in the assembly (robot coordinates, mm), for editing.",
        "- Parts starting with `l_` and `r_` are left and right mirror images — print both.",
        "",
        "| Part | Side facing up when printing | Size on the bed, mm (x × y × z) |",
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
        for f in d.iterdir():                 # a part that no longer exists (renamed) does not linger
            if f.suffix in (".stl", ".step") and f.stem not in {p.name for p in parts}:
                f.unlink()
    tmp = Path(tempfile.mkdtemp(prefix="exports_"))
    rows = []
    for p in parts:
        s = ck.on_bed(p.solid, p.print_up)
        V, F = render.tessellate(s, P.stage2_checks.mesh_tol, P.stage2_checks.mesh_ang)
        render.write_stl(stl / f"{p.name}.stl", V, F)
        new = tmp / f"{p.name}.step"
        export_step(p.solid, str(new))
        if _same_step(new, step / new.name):  # keep the old file when only the export time differs
            new.unlink()
        else:
            new.replace(step / new.name)
        bb = s.bounding_box().size
        rows.append((p.name, p.print_up, bb.X, bb.Y, bb.Z))
        print(f"[{time.time() - t0:6.1f}s] {p.name}", flush=True)
    tmp.rmdir()
    n_asm = assembly_stl(parts)
    print(f"[{time.time() - t0:6.1f}s] {ASSEMBLY.relative_to(ROOT)}: {n_asm:,} triangles, {ASSEMBLY.stat().st_size / 1e6:.1f} MB", flush=True)
    (OUT / "README.md").write_text(readme(P, rows, n_asm), encoding="utf-8")
    print(f"[{time.time() - t0:6.1f}s] done — {len(rows)} parts → {OUT.relative_to(ROOT)}", flush=True)


if __name__ == "__main__":
    main()
