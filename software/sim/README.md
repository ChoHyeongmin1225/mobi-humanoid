# sim

MuJoCo 모델 생성·검사(SPEC 10장). 생성된 파일은 손으로 고치지 않는다.

- `mjcf/box_backpack.xml`, `mjcf/box_inside.xml`: 단계 1 상자 모델(OpenCR 백팩 / 몸통 안). `python -m sim.scripts.gen_mjcf`
- `scripts/gen_mjcf.py`: params → `hardware/cad/assemblies/skeleton.py` → MJCF. 영점에서 이미 겹친 쌍만 exclude.
- `scripts/range_sweep.py`: 관절 범위 간섭 훑기(단계 1 완료 기준).
- `scripts/static_torque.py`: 자세별 정적 관절 토크(대략치).
- 단계 3: CAD 질량·관성으로 MJCF 재생성, 액추에이터 모델, 토크 게이트, URDF.
