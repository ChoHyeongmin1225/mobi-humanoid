# Hardware — build it

Mobi's mechanical design and assembly material. Every dimension is read from one file, [`params/robot.yaml`](../params/robot.yaml),
which the software reads too.

| Folder | What is in it |
| --- | --- |
| [`assembly/`](assembly/README.md) | **Assembly manual** (README.md), [bill of materials](assembly/bom.md), [print list](assembly/print_list.md), assembly-step source (`steps.yaml`), power-hub layout (`hub.yaml`), figures (`img/`) — in Korean |
| [`exports/`](exports/README.md) | Ready-to-use 3D files — STL in print orientation and STEP for every printed part, and the whole robot as one STL |
| [`cad/`](cad) | build123d CAD code — `parts/` (parts), `assemblies/` (assemblies), checks and outputs per stage (`stage0` – `stage51`), `blueprint` (assembly page), `exports`, `readme_media` |
| [`refs/`](refs/README.md) | Four concept images (front, back, side, top) |
| [`power_board_candidate/`](power_board_candidate/README.md) | A custom power board kept as a candidate for a later version — Unit 1 does not use it |

## Common commands

Run from the repository root after `source env.sh`.

```bash
python -m cad.vendor fetch       # official vendor STEP files and drawings into vendor/ (not committed)
python -m cad.stage2 --quick     # part CAD, interference and print checks (~1 min) → out/stage2/ (stl/, step/)
python -m cad.exports            # print-ready STL/STEP and the whole-robot STL → hardware/exports/
python -m cad.assembly51 check   # virtual assembly check (3 min) → assembly/check.json
python -m cad.docs51 all         # rebuild the assembly manual, BOM, print list and figures (2 min)
python -m cad.blueprint          # assembly and blueprint page (~1 min) → out/blueprint/
```

After a shape change the checks and the simulation models must be rebuilt too — the order is in the command table of
[CLAUDE.md](../CLAUDE.md) (in Korean).
