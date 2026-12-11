# Hardware — build it

Mobi's mechanical design and assembly material. Every dimension is read from one parameter file, which the software
reads too: [`params/v2.yaml`](../params/v2.yaml) for the second generation (v2) and [`params/robot.yaml`](../params/robot.yaml)
for the first (v1). The v2 files sit next to the v1 ones in `v2/` subfolders.

## v2 (second generation)

| Folder | What is in it |
| --- | --- |
| [`cad/v2/`](cad/v2) | build123d CAD code — rounded shell and servo blocks (`torso`, `leg`, `upper`, `style`, `hd1910` for the servo envelope), whole robot (`robot`), assembly check (`assembly`), joint ranges (`ranges`), slicer masses (`slice`), simulation model (`sim_export`), print files (`export`), renders (`look`, `figs`), assembly-manual draft (`manual`), README media (`readme_media`) |
| [`assembly/v2/`](assembly/v2) | The English **[build guide PDF](assembly/v2/Mobi_v2_build_guide.pdf)**, the assembly manual draft ([manual.md](assembly/v2/manual.md)) and the [test-print checklist](assembly/v2/test_prints.md) — the last two in Korean |
| [`refs/`](refs/README.md) | The concept images — shared with v1 (the v2 colors and chest triangle follow the front image) |
| [`exports/v2/`](exports/v2/README.md) | Ready-to-use 3D files — STL in print orientation and STEP for every printed part, and illustration STL of the bought parts (`stl/bought/`, not for printing). Written by `python -m cad.v2.export release` (`python -m cad.v2.export` writes a draft copy to `out/v2/export/`) |

Common commands, from the repository root after `source env.sh`:

```bash
python -m cad.v2.robot           # whole-robot CAD: part masses, height and a figure (~1 min) → out/v2/cad/
python -m cad.v2.look            # renders and a turntable GIF → out/v2/look/
python -m cad.v2.export          # print files (STL in print orientation, STEP) → out/v2/export/
python -m cad.v2.readme_media    # the top-level README's media and generated blocks → docs/media/v2/
```

After a shape change the checks, the simulation model and the walking policy must be rebuilt too — the order is in the
v2 paragraph of [CLAUDE.md](../CLAUDE.md) (in Korean).

## v1 (first generation)

| Folder | What is in it |
| --- | --- |
| [`assembly/`](assembly/README.md) | **Assembly manual** (README.md), [bill of materials](assembly/bom.md), [print list](assembly/print_list.md), assembly-step source (`steps.yaml`), power-hub layout (`hub.yaml`), figures (`img/`) — in Korean |
| [`exports/`](exports/README.md) | Ready-to-use 3D files — STL in print orientation and STEP for every printed part, and the whole robot as one STL |
| [`cad/`](cad) | build123d CAD code — `parts/` (parts), `assemblies/` (assemblies), checks and outputs per stage (`stage0` – `stage51`), `blueprint` (assembly page), `exports`, `readme_media` |
| [`refs/`](refs/README.md) | Four concept images (front, back, side, top) |
| [`power_board_candidate/`](power_board_candidate/README.md) | A custom power board kept as a candidate for a later version — Unit 1 does not use it |

## Common commands (v1)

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
