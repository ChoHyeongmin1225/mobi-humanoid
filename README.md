# 폰 얼굴 휴머노이드 (작업 이름 `phone_humanoid`)

갤럭시 S23 Ultra를 얼굴로 쓰는 20자유도(XL430 20개) 이족 휴머노이드의 기구 CAD와 시뮬레이션 모델이다.
설계서는 [SPEC.md](SPEC.md)이고, 모든 치수는 [params/robot.yaml](params/robot.yaml) 하나에서만 읽는다.
프로젝트 이름은 아직 정하지 않았다(SPEC 12장 9번).

## 단계

| 단계 | 내용 | 상태 |
| --- | --- | --- |
| 0 준비 | 저장소, params, XL430·폰·더미 폰 모델 | 완료 — [보고서](docs/reports/stage0.md) |
| 1 골격 | 관절 좌표계, 박스 모델 MJCF, 참고 그림 겹침 (+ 전장 배치 두 안, 정적 토크) | 보고 — [보고서](docs/reports/stage1.md) |
| 2 부품 CAD | 브래킷·몸통·팔·다리·발·머리 트레이·자석 앞 테·더미 폰 | 대기 |
| 3 시뮬 | CAD 질량·관성 MJCF, 액추에이터 모델, 토크 게이트 | 대기 |
| 4–6 | 전장·펌웨어, 출력·조립, 앱 | 대기 |

## 준비

```bash
cd /opt/workspace/phone_humanoid
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
source env.sh                 # ROS 경로 비움 + .venv + MUJOCO_GL=egl
python -m cad.vendor fetch    # ROBOTIS 공식 STEP·도면(저장소에 넣지 않음)
```

## 실행

```bash
source env.sh
python -m cad.stage0            # 단계 0 산출물(약 3분): out/step, out/stl, 그림, docs/reports/stage0_checks.md
python -m cad.stage0 --no-compare   # 공식 STEP 대조 빼고(10초 안)
python -m pytest -q             # 전체 테스트(약 3분)
python -m pytest -q -m "not slow"   # 빠른 것만(공식 STEP 대조 뺌)
python -m cad.stage1            # 단계 1 산출물(약 15초): sim/mjcf, 그림, docs/reports/stage1_checks.md
python -m sim.scripts.gen_mjcf  # MJCF만 다시 만들기
python -m sim.scripts.range_sweep --placement backpack   # 관절 범위 간섭
python -m sim.scripts.static_torque --placement backpack # 정적 토크
```

## 구조

```
SPEC.md               설계서(사용자 문서, 고치지 않음)
params/robot.yaml     모든 치수 + 등급 표(확정·제안·초기값·TBD)
refs/                 참고 그림 4장(정면·후면·측면·위)
vendor/robotis/       XL430 공식 STEP·도면(내려받음, 커밋 안 함)
cad/                  build123d 코드
  params.py           params 로더(TBD 값은 숫자로 못 씀, 읽기 전용)
  parts/              xl430.py, phone.py, dummy_phone.py
  assemblies/         skeleton.py(골격·상자 모델, 전장 배치)
  refs.py             참고 그림 축척·겹침
  compare.py          모델 vs 공식 STEP 대조
  render.py, figures.py   오프스크린 렌더(MuJoCo EGL), 보고서 그림
  export.py, vendor.py, stage0.py, stage1.py
out/                  stl/, step/, renders/ (다시 만들면 생김, 커밋 안 함)
sim/mjcf/             생성된 MJCF(box_backpack.xml, box_inside.xml) — 손으로 고치지 않음
sim/scripts/          gen_mjcf.py, range_sweep.py, static_torque.py
protocol/ firmware/ app/   다음 단계
docs/reports/         단계 보고서와 그림
docs/DECISIONS.md     사용자 결정 기록
tests/                pytest
```

## 규칙(요약)

- 치수는 `params/robot.yaml`에서만 읽는다. `cad/parts`, `cad/assemblies`에 숫자를 직접 쓰면 테스트가 실패한다.
- 제조사 부품 치수는 공식 STEP·데이터시트에서 가져온다. 모르는 값은 `TBD`로 두고 묻는다.
- 단계가 끝나면 렌더(정면·측면·위)와 보고서를 `docs/reports/`에 남기고 멈춘다.
