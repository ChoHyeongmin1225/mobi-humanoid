# CLAUDE.md — phone_humanoid

먼저 [SPEC.md](SPEC.md)(설계서)와 이 파일을 읽는다. 공용 랩실 PC 규칙은 `/opt/workspace/AGENTS.md`를 따른다.

## 작업 규칙(SPEC 11장 + 단계 0에서 정한 것)

- 치수는 `params/robot.yaml`에서만 읽는다(`from cad.params import load`). `cad/parts`·`cad/assemblies`에는 숫자를
  직접 쓰지 않는다 — `tests/test_no_magic_numbers.py`가 0·1·2·0.5와 각도 90·180·270·360 말고는 막는다.
- params 값마다 등급(확정·제안·초기값·TBD)이 맨 아래 `grades` 표에 있다. 값을 더하면 등급도 더한다(로더가 검사).
- `TBD` 값은 숫자로 쓰면 `TBDError`가 난다. 추측해서 채우지 말고 사용자에게 묻는다(SPEC 12장).
- 제조사 파일은 `vendor/`에 받되 커밋하지 않는다(`python -m cad.vendor fetch`, sha256 확인).
- 단계가 끝나면 렌더(정면·측면·위)와 짧은 보고서(바뀐 값, 남은 문제)를 `docs/reports/`에 쓰고 멈춘다.
  보고서는 한국어, 쉬운 말, 표로 쓴다. 사용자가 고를 것은 번호를 붙인다.
- `out/`은 커밋하지 않는다(다시 만들면 생김). `docs/reports/stage*/`의 그림은 커밋한다.
- `sim/collision/obb.yaml`·`cases.yaml`도 생성 파일이다(`python -m sim.collision.build`, MJCF sha를 적어 테스트가 대조).
- `sim/mjcf/*.xml`은 생성 파일이다. 손으로 고치지 않고 `python -m sim.scripts.gen_mjcf`(단계 1)·`gen_mjcf2`(단계 2)로
  다시 만든다(테스트가 비교).
- 단계 2 부품은 `cad/parts/prim.py`의 기본 형상(상자·원기둥)으로 짓는다. 붙이는 형상이 그대로 MJCF 충돌 형상이 되고,
  왼쪽 부품만 만들어 오른쪽은 거울상. 범위 간섭 예외는 `tests/test_stage2.py` KNOWN_IN_RANGE에 적는다.
- params는 SPEC 4장 블록 + 저장소가 더한 값이다. SPEC 값과 다르게 두려면 tests/test_params.py의
  SPEC_DEVIATIONS에 이유와 함께 적고 보고서에 쓴다(테스트가 대조).
- 사용자 결정은 `docs/DECISIONS.md`에 적는다. GitHub(비공개)에는 전체 완성 후 한 번에 올린다(2026-11-10 결정).
- 1호기는 다이나믹셀(R3: 고관절 롤 XM430-W350 + 무릎 XC430-W240 + XL430 16개, OpenCR — SPEC v1.9, R0·R4는 비교), 공개판은 검증 뒤 ST3215 계열(2026-11-10 결정).
- 1호기는 덮개·마감 없이 단계 3.5 스켈레톤 모양 그대로다(SPEC v1.11, params `finish`). 덮개·외장 초안 코드(cad/parts/covers.py, cad/stage35.py)와
  params `covers`·`exterior`는 지웠고 git 기록(5478c64까지)에만 있다. 덮개 여유 표는 공개판 선택 부품용으로 docs/reports/stage35_skeleton.md에.
  옮길 때를 위한 규칙: 관절 축 위치·링크 길이는 params 하나로(서보 종류와 상관없이), 서보를 잡는 모양만 서보 종류별로
  갈라지게 부품을 나눈다. 펌웨어 서보 통신은 한 층으로 감싸 Dynamixel 2.0을 먼저, Feetech STS를 같은 함수로 붙인다
  (`bench/servo_bus.py` 두 드라이버 기준). 시뮬 `actuators`에 ST3215·HS를 두고 1호기 결과가 바뀔 때마다 C2를 같이 돌린다.
- 넘어짐 판정·머리 반사·끄기 자세는 params `safety`, 시선 한계는 `neck.gaze`(v0.11, docs/DECISIONS.md 2026-11-12). SPEC 5·6·8장 문구는 v1.12에서
  고치며 그때까지 이 값이 SPEC보다 우선한다.
- 보고서는 md 파일을 SendUserFile(display attach)로 보낸다.
- **스스로 정하기(SPEC v1.16 11장, 2026-11-13~):** 문제가 생겨도 멈추고 묻지 않는다. 판단 순서는 가. 서보와 폰 보호(8장 공통 ①②, 넘어짐 화면 먼저 0) → 나. 걷기(게이트, 서보를 뺀 질량 1,465 g)
  → 다. 값 → 라. 꼭 써야 하는 자세 → 마. 정면 모습. 기준을 못 넘으면 모양을 고치고 → 쓰지 않는 범위를 줄이고 → 같은 문제를 세 번 풀어도 남으면 '알려진 예외'(정지턱·가드 하중 기준에만)로 적고 간다.
  정한 것은 **정하는 그 자리에서** `docs/DECISIONS.md` '스스로 정한 것' 표에 한 줄(문제·고른 안·버린 안·까닭·되돌리는 방법)로 적는다(tests/test_stage37.py가 표를 본다). 단계 보고서 맨 위에는
  'SPEC와 달라진 점 / 알려진 예외 / 뒤집을 수 있는 결정' 표를 두고 남은 위험을 통과한 것보다 먼저 적는다. 멈추는 경우는 넷뿐: 돈이 더 드는 변경, SPEC 2장 확정 사양 변경, 가·나가 안 풀림, 저장소 밖 영향(출력·구매·벤치·GitHub).
- **1호기 전원(SPEC v1.17, 2026-11-13 사용자 결정 — 스스로 바꾸지 않는다):** 주문 기판 없이 상용 스위치 모듈 Pololu #2813(뒤벽 안쪽, 강제 끄기 구멍) + 만능기판 허브(손납땜, `docs/assembly/hub.yaml`). 배터리 → 퓨즈 15 A → 모듈 → 허브 VDD·OpenCR. 버튼은 모듈 A(켜기 전용)와 OpenCR SENSE로 다이오드 2개로 나뉘고, 보드가 OFF를 High로 해 끈다(예전 LTC2954 /KILL과 극성 반대). 직접 만드는 기판 회로는 `docs/power_board_candidate/`에 판매판 후보로만 남긴다. 조립 순서는 허브(T1)가 몸통 서보(T2)보다 먼저다.
- 형상을 바꾸면(구멍·홈·덧살 포함) `python -m cad.assembly51 check`를 다시 돌린다 — `tests/test_stage51.py`가 `docs/assembly/check.json`의 지문(조립 단계 + 모든 부품 형상 + 나사 목록)을 본다.
  정지턱·가드 상자를 붙일 때는 그 밑의 나사 자리를 덮지 않는지 같이 본다(3.7에서 네 곳이 덮였다 — `brackets.face_cuts`의 `part` 인자가 덮인 구멍을 뺀다).
- **보행 연구(W0–W3, 2026-11-14~, 브랜치 `walk-rl`):** 사용자 문서 「넘어지듯 걷는 소형 휴머노이드 — 보행 연구·RL 설계서 v0.1」(claude.ai 페이지 주소 생략 — Claude Docs 문서라 docs 도구로 읽는다)의 가상 단계다. **커밋은 `walk-rl` 브랜치에만 한다**(사용자: "진행하기 전에 브랜치를 분리해줘"). main은 5-1·구매 부품 상태 그대로 둔다.
  설정과 견주는 서보(XC430-W150)·서보 구성(W1~W3)은 `params/walk.yaml`에 두고 `sim.walk.robot_params()`가 메모리에서만 robot.yaml에 더한다 — **robot.yaml과 SPEC.md는 고치지 않는다**(W0–W3는 사양서를 바꾸지 않는다. v1.18은 관문 G1 뒤 사용자 몫). 코드는 `sim/walk/`, 보고서는 `docs/reports/walk_w*.md`, 단계 결과는 `docs/reports/walk_w*/summary.json`(커밋).
  W0 기준선 → W1 서보 모델 → W2 RL(조건 B0–B5) → W3 공동 설계 → 관문 G1(하드웨어 결정은 사용자). **W3까지 끝났고(2026-11-17, 보고서 `docs/reports/walk_w3.md`) 관문 G1에서 멈춰 있다** — 서보 구성·발·발 간격과 '정할 것' 10개를 사용자가 정하기 전에는 다음 일(마지막 정책 학습, 굴림 발판 CAD, SPEC v1.18)을 시작하지 않는다. 문서 끝 '정할 것' 10개는 사용자가 정하고, 그동안은 문서의 추천안을 작업 가정으로 쓴다.
  사람 자료(Fukuchi 2018, CC BY 4.0, 약 690 MB)는 `vendor/fukuchi2018/`에 받고 커밋하지 않는다.
- 긴 실행(게이트·감시 빌드·판정 한 벌)이 도는 동안에는 `params/robot.yaml`과 `sim/` 코드를 고치지 않는다 — 일꾼이 params를 일마다 다시 읽어, 쓰는 도중의 파일을 읽으면 실행이 죽는다(2026-11-13 게이트가 그렇게 죽음).

## 실행 환경

- `source env.sh` — 셸의 ROS 경로(PYTHONPATH, LD_LIBRARY_PATH)를 비우고 `.venv`를 켜고 `MUJOCO_GL=egl`.
- 렌더는 오프스크린(MuJoCo EGL)만 쓴다. 창을 띄우지 않는다(랩실 모니터에 뜬다).
- 사용자는 Remote Control로 본다 → 결과 그림·보고서는 SendUserFile로 보낸다.

## 좌표계

- 로봇: x 앞, y 왼쪽, z 위(REP-103). `base_link` 원점 = 좌우 고관절 피치 축 중간(SPEC 3장).
- XL430: ROBOTIS STEP 좌표계 그대로 — 원점 = 출력축 위·몸체 두께 가운데, +z 혼 쪽, +y 축에서 가까운 끝면.
- 폰: 원점 = 폰 가운데, +X 오른쪽 변, +Y 윗변(앞 카메라), +Z 화면. `phone.mount_location()`이 로봇 방향으로 돌린다.
- 관절 각도: 축(x·y·z, 좌우 같은 축)에 대한 오른손 법칙. y축은 +면 아래로 뻗은 끝이 뒤로(다리·팔 앞으로 = −,
  무릎 굽힘 = +, 발끝 올림 = −, 고개 숙임 = +). x축은 +면 끝이 +y로(오른쪽 바깥 = −, 왼쪽 바깥 = +).
  params `joint_ranges`가 SPEC 3장 범위를 이 부호로 적은 것이다.

## 명령

| 할 일 | 명령 |
| --- | --- |
| 단계 0 산출물 | `python -m cad.stage0` (약 3분, `--no-compare`면 10초) |
| 단계 1 산출물 | `python -m cad.stage1` (약 15초) |
| 단계 2 산출물 | `python -m cad.stage2` (약 2분, `--quick`은 1분) |
| 테스트 | `python -m pytest -q` (약 3분), 빠른 것만 `-m "not slow"` |
| 자기 충돌 감시 모델(2.1 A) | `python -m sim.collision.build` (약 28분, `--fast` 3분) → `sim/collision/obb.yaml`·`cases.yaml`, 접촉 지도 |
| 슬라이서 질량(2.1 B) | `python -m cad.slicer_mass` (단계 2 STL 필요, PrusaSlicer는 `vendor/tools`에 풀어 둠 — 저장소 밖) |
| 케이블 길이·그림(2.1 C) | `python -m cad.cables` |
| 배터리 팩 주문 그림(2.1 H) | `python -m cad.battery_drawing` |
| 정적 토크(한 발 서기 등) | `python -m sim.scripts.static_torque` (단계 2 부품 모델) |
| 단계 3 모델 | `python -m sim.stage3.model` (약 45초) → `sim/mjcf/robot_stage3_{xl,xm,xc,xlg,st,xmr,xmc}.xml`·`sim/urdf/…` (xmr = 1호기 R0, 고관절 롤만 XM430; xmc = R3, + 무릎 XC430-W240) |
| 단계 3 보행 명령 → 감시 모델 | `python -m sim.stage3.gate --gait-poses` (5초) → `sim/collision/gait_poses.npz`, 그다음 `python -m sim.collision.build` (감시가 보행을 막지 않게 여유를 정함) |
| 단계 3 토크 게이트 | `python -m sim.stage3.gate` (약 4분, 8프로세스, `--quick`은 무작위화 없이 1분 반) → `out/reports/stage3.json`, 그다음 `python -m sim.stage3.figures` → `docs/reports/stage3/*.png` |
| 단계 3.1 걸음새 찾기 | `python -m sim.stage3.gate31 search` (약 10분, 8프로세스) → `sim/stage3/best31.yaml` (안 A·B·C·C2·R1·R2 × 보행 0.10·0.15·옆 40) |
| 단계 3.1 게이트 | `python -m sim.stage3.gate31 gate` (약 25분, 10.2·11.1 V + 64벌) → `out/reports/stage31.json`, 그다음 `python -m sim.stage3.figures31` |
| 단계 3.2 R0 걸음새 찾기 | `python -m sim.stage3.gate32 search` (약 2분) → `sim/stage3/best32.yaml` (R0만, R1·R2·C2는 best31) |
| 단계 3.2 R0 무릎 낮추기 | `python -m sim.stage3.gate32 knee` (약 3분) → `sim/stage3/knee32.yaml`·`out/reports/knee32_grid.json`, 그다음 `knee-side`(옆걸음, 약 1분) |
| 단계 3.2 게이트 | `python -m sim.stage3.gate32 gate` (약 10분, R0·R1·R2·C2, 동작 두 갈래 판정) → `out/reports/stage32.json`, 그다음 `gate32 stand`(서기 무릎 20·15° 비교, 1분 반)·`gate32 bench-ref`(→ `bench/sim_ref.json`)·`python -m sim.stage3.figures32` |
| 단계 3.3 기구 정지턱 | params `stops`(관절 범위 + 5°에서 출력물끼리) → 부품에 저절로 붙는다(`cad/parts/stops.py`), 그림 `python -m cad.stage33` → `docs/reports/stage33/stops.png`. 형상을 바꾸면 `cad.stage2.export`·`cad.slicer_mass`(params print_mass_g)·`gen_mjcf`·`gen_mjcf2`·`sim.stage3.model`·`sim.collision.build`를 다시 |
| 단계 3.3 R3 걸음새·게이트 | `python -m sim.stage3.gate33 search` (2분) → `best33.yaml`, `gate33 gate` (약 12분, R0·R3·C2 + R1·R2 짧은 동작) → `out/reports/stage33.json`, `gate33 comx` (앞뒤 무게중심 추정 켬/끔, 3분) → `out/reports/stage33_comx.json`, `gate33 bench-ref` → `bench/sim_ref.json`, 그다음 `python -m sim.stage3.figures33`. 감시 모델을 다시 만들면 `python -m sim.stage3.monitor33`(1호기 걸음새를 막지 않는지, 명령마다) |
| 단계 3.4 A 정지턱 힘 표 | `python -m sim.scripts.stops34` (10초) → `out/reports/stage34_stops.json`·`.md` — 정지 각·서보 틈·설계 하중 응력(붙은 면·내민 끝)·처짐, 무릎 120° 훑기. 정지턱 모양을 바꾸면 `cad.stage2`(출력 검사 — 서포트)·`cad.slicer_mass`·`gen_mjcf2`·`sim.stage3.model`·`sim.collision.build` → `monitor33` |
| 단계 3.4 A 토크 끔 무너짐 | `python -m sim.scripts.collapse34` (1분) → `out/reports/stage34_collapse.json` — 앉은 자세에서 토크를 끈 채 뒤·옆으로, 서보끼리 닿음. v0.11에서 토크 끔을 고침(전에는 마지막 토크 명령이 남아 있었다). 끄기 자세 확인은 `recheck36 shutdown` |
| 단계 3.4 B~D 시뮬 | `python -m sim.stage3.gate34 target` (B 앞뒤 목표 0~+8 mm, 약 50분) → `joints` (C 관절별·옆 쏠림 적분, 10분) → `robust` (D 엔코더·백래시, 4분) → params `stage3.com_x_est.target_mm`를 고른 값으로 → `gate` (3.4 게이트 표, 12분) → `bench-ref` → `python -m sim.stage3.figures34`. 외장 덮개 자리값은 v1.11에서 0(params `finish.sim_exterior_placeholder_g`) |
| 단계 3.5 덮개 밑그림 | `python -m cad.stage35_skeleton` (약 6분, 8프로세스; `--renders` 40초, `--cached` 표·지도만 40초, `--color` 실제 색 정면·3/4 앞 그림자 없음/있음 40초) → `docs/reports/stage35_skeleton/`(스켈레톤 정면·옆·뒤·3/4 앞, 치수선 판, 여유 지도)·`out/reports/stage35_skeleton.json`·`_tables.md` — 부위 상자 면을 5 mm 칸으로 나눠 범위 안·꼭 써야 하는 자세·보행에서 다른 부품까지 거리 |
| 단계 3.6 머리 CAD | `python -m cad.stage36` (10초) → `out/reports/stage36_cad.json`·`docs/reports/stage36/head_phones.png` — 가장 작은 폰 뒤에 숨음, 키(세 폰), 가장 큰 폰 목 틈(팬·틸트 격자), 머리 부품 질량 |
| 단계 3.6 머리 시뮬 | `python -m sim.stage3.head36 all` (1분, 10프로세스) → `out/reports/stage36_head.json` — 정적·동적 목 토크, 폰 앞 방향 하중(물리 단계마다 프로브), 넘어짐 머리 반사 변형 8가지 × 40번(params `stage3.head36`) |
| 단계 3.6 질량 게이트 | `python -m sim.stage3.gate36 gate` (약 20분) → `joints` (12분) → `bench-ref`(→ `bench/sim_ref.json`) → `tables`(→ `out/reports/stage36_tables.md`). R3·R0·R4(xmca)·C2 + R1·R2 짧은 동작 |
| 단계 3.6 영상 | `python -m sim.stage3.video36 all` (약 15분) → `out/videos/*.mp4`(커밋 안 함, imageio-ffmpeg의 ffmpeg)·`docs/reports/stage36_videos/*.png`(장면 6장)·`out/reports/stage36_videos.json`. 하나만은 `one 이름` |
| 3.6 다시 확인(v0.11 답) | `python -m sim.stage3.recheck36 reflex` (3분) → `reflex-verify`, `head`, `squat` (5분, spawn) → `squat-gate`, `sit` (5분), `shutdown` → `shutdown-options` → `knee-gap`, `summary` → `out/reports/stage36_recheck.json`·`docs/reports/stage36_recheck/*.png`. CAD를 쓰는 일꾼은 spawn으로(fork면 멈춤) |
| 단계 3.7 판정 ①(정지턱 구간 서보 틈) | `python -m sim.scripts.stops37 zones --step 1` (3분) → `out/reports/stage37_stop_zones.json` — 정지턱에 닿은 자세 둘레에서 새로 생긴 1 mm 아래 서보 틈 |
| 단계 3.7 판정 모델 한 벌 | `python -m sim.stage3.stage37 judge` (10분, 12프로세스) → `out/reports/stage37.json` — 무너짐 20번 × 3모델(판정·v1.14 구속·기본 접촉), 넘어짐 네 묶음 × 4모델, 정지턱·가드·서보 몸체 하중 표, 서보끼리 가장 가까운 거리. 하중 표만 다시는 `stage37 loads14`(시뮬 없음), 정지턱 단단함은 `python -m sim.stage3.judge table` |
| 단계 3.7 표·그림·영상 | `python -m sim.stage3.stage37_report tables`(→ `out/reports/stage37_tables.md`) · `front`(정면 전후, 기준 그림은 `front-ref docs/reports/stage37/params_v014.yaml`) · `stops` · `legs-guard`, `python -m sim.stage3.video37 all`(1분) |
| 정지턱·가드 모양을 바꾼 뒤 순서 | `cad.stage2 --quick` → `cad.slicer_mass` → params `print_mass_g` → `gen_mjcf` → `gen_mjcf2` → `sim.stage3.model` → `stops37 zones` → `stage37 judge` → `stage3.gate --gait-poses` → `sim.collision.build` → `monitor33` → `recheck36 squat`·`sit`·`squat-gate` → `gate36 gate`·`joints`·`tables` |
| 단계 5-1 나사·부속 목록 | `python -m cad.fasteners` (2초) → `out/reports/stage51_fasteners.json` — 구멍·머리 자리에서 나사 규격·수량·방향을 뽑는다(R3 서보 구성). 질량 모델(`sim.stage3.model`)·슬라이서 합계도 이 목록으로 센다 |
| 단계 5-1 조립 검사 | `python -m cad.assembly51 check` (3분) → `docs/assembly/check.json`·`out/reports/stage51_assembly.json` — 단계 원본은 `docs/assembly/steps.yaml`. 넣는 길(겹침)과 나사마다 공구 길. 끼움 홈 방향을 바꾸면 `explore 관절`로 걸리지 않는 각부터 |
| 단계 5-1 문서 | `python -m cad.docs51 all` (2분) → `docs/assembly/README.md`(조립 설명서)·`bom.md`·`print_list.md`·`img/`. 값·구매처는 `docs/assembly/bom.yaml`, 머리말·꼬리말은 `manual_head.md` 등 — 생성된 md는 손으로 고치지 않는다. 만능기판 허브 배치는 `docs/assembly/hub.yaml`(`python -m cad.docs51 hub` → `hub_layout.png`·`force_off.png`, 구멍 겹침·넷 연결 검사는 `cad.docs51.hub_check` — 테스트가 본다). YAML에서 `OFF`·`ON`은 참·거짓으로 읽히니 따옴표로 쓴다 |
| 조립·설계도 페이지 | `python -m cad.blueprint` (약 1분) → `out/blueprint/`(`index.html` + `data/*.json` + `img/*.webp`, 로컬 확인은 `preview.html`). 페이지 원본은 `web/blueprint/index.html`(글·모양·동작), 숫자는 모두 이 명령이 CAD·params에서 뽑는다 — 부품마다 형상 요소(붙이는·빼는 기본 형상)·여섯 방향 투영 선·메시, 관절 축·서보 자리·조립 단계·나사·출력 목록. 설계가 바뀌면 다시 돌리고 같은 Artifact 주소(claude.ai 페이지 주소 생략, 2026-11-13 첫 게시)에 다시 올린다(2026-11-14부터 링크로 공유된 상태라 올리면 보는 사람에게 바로 바뀐다 — 올리기 전에 사용자에게 묻는다) — `url` = 그 주소, `file_path` = `out/blueprint/index.html`, `files` = `data/`·`img/` 전부, `root` = `out/blueprint`. 테스트 `tests/test_blueprint.py`(투영 좌표·형상 요소). |
| 사서 쓰는 부품 외곽 STEP | `python -m cad.bought` (20초) → `out/step/bought/`(OpenCR·배터리 팩·전원 허브·XIAO·충전 모듈을 제 좌표계로, `bought_in_place.step`은 로봇 좌표 그대로, `README.md`에 자리 표). `check`는 영점 자세에서 다른 부품과 겹침만, `measure`는 공식 파일(OpenCR STEP, XIAO 3D 모델 zip — `cad.vendor fetch`)·받은 충전 모듈 모델과 params 값 대조. 형상은 `cad/parts/bought.py`(세부 부품 없이 — 근거는 params `opencr.parts`·`torso_parts.xiao`·`torso_parts.charger.model`, `docs/assembly/hub.yaml`, 팩 주문 그림). 부품의 붙이는 상자(설계 외곽·시뮬 질량 자리)는 그대로 두고 정밀 형상(`solid_fn`)만 바꾼다 — 붙이는 상자를 하나라도 바꾸면 `gen_mjcf2` → `sim.collision.build`(파일 해시)와 `cad.assembly51 check`(지문)를 다시. 테스트 `tests/test_bought.py`. 충전 모듈은 사용자가 준 GrabCAD 모델(`vendor/grabcad/` — 로그인해서 손으로 받는 파일, `cad/vendor.py` MANUAL) 기준이고 기판 크기는 params `torso_parts.charger.board`(받은 모델 38 × 28 그대로 — 판매처 표기 40 × 37로 바꾸면 자리만 비례해 늘린다). MagSafe 링·케이스 낀 폰은 근거 자료가 없어 자리값 그대로다(DECISIONS 2026-11-14). |
| 보행 연구 W0 스윕·H1 | `python -m sim.walk.w0 sweep` (5,616번, 10프로세스 약 17분) → `out/reports/walk_w0_sweep.json`, `h1`(속도마다 가장 나은 걸음새와 막히는 관절), `baseline`(기준 걸음 지표·폰 하중), `summary`(→ `docs/reports/walk_w0/summary.json`), 그림은 `python -m sim.walk.w0_figures`. 지금 걸음(조건 B0)은 `sim/walk/zmp.py`가 기록기(`record.py`)와 함께 돌리고 지표는 `metrics.py`(로봇·사람 같은 식). 밀림 회복은 `python -m sim.walk.push b0`(45초) |
| 보행 연구 W0 속도 예산 | `python -m sim.walk.budget search` (약 3만 개, 2분) → `out/reports/walk_w0_budget.json`, `table`은 천장 표. 걸음 방식(웅크림·편 무릎 평발·편 무릎 굴림 발) × 서보 구성(R3·W1·W2·W3)의 기준 동작을 만들어 역동역학으로 본다(시뮬 없음). 천장은 '한발 지지 가운데만(core)'과 '다리 바뀜 포함(full)' 두 값 — 격자는 `params/walk.yaml` `budget` |
| 보행 연구 W0 사람 자료 | `python -m sim.walk.human fetch`(약 690 MB, md5 확인) → `run`(382시도, 10초) → `table`. 내려받은 자료를 읽을 때는 `python -I -c "import sys; sys.path.insert(0, '.'); from sim.walk import human; human.run(10); human.table()"`처럼 격리 모드로 돌린다 |
| 보행 연구 W1 서보 모델 | `python -m sim.walk.w1 bench`(시험대 값) · `factors`(게이트 걸음새를 서보 값만 바꿔) · `ceiling`(W0에서 걸은 걸음새를 실물 값으로 다시) · `summary`(→ `docs/reports/walk_w1/summary.json`), 그림 `python -m sim.walk.w1_figures`. 서보 법칙은 `sim/walk/servo.py`(`ServoLaw` — 관절 배열 식, `WalkSim` = 사양서 Sim + 법칙, `Bench` = 한 축 시험대), 값 묶음은 `params/walk.yaml` `servo_model.sets`(`spec` = 사양서 그대로·비트까지 같음, `sysid` = ToddlerBot이 실물로 맞춘 값). 걸음에 묶음을 쓰려면 `zmp.run(..., servo_set="sysid")`. 다른 로봇으로 속도 예산 맞춰 보기는 `python -m sim.walk.calib run`(2분) |
| 보행 연구 W2 학습(RL) | 학습 환경은 따로 둔 `.venv-rl`(uv, mjlab — mujoco 3.11이라 설계용 `.venv`와 같이 못 쓴다. 커밋 안 함): `.venv-rl/bin/python -m sim.walk.rl.train --cond B3 --foot flat --seed 1 --iters 2000` → `out/rl/<조건>_<발>_R3_s<씨앗>[_태그]/`(갱신 한 번 0.7초, GPU 5.5 GB). 묶음은 `-m sim.walk.rl.batch main b1 h5 h3 --seeds 1 2 3 4 5`(끝난 실행은 건너뛰고, 다른 사용자의 GPU 작업이 있으면 기다린다 — 기록 `out/rl/batch.log`). 끝나면 `-m sim.walk.rl.export <폴더>`가 정책을 `policy.npz`·`policy.json`으로 내보낸다(묶음은 저절로). 조건: B1(ZMP 참조 따라 하기)·B2(서보 속도 한계 없음)·B3(정확한 한계)·B4(+ 포획 구조·옆 방향)·B5(+ 낙하 모양), 발: `flat`·`rocker`·`toe`(+ `66`이면 발 간격 66 mm). 설정은 `params/walk.yaml` `rl`·`randomize`, 시험 때 값만 바꾸려면 환경 변수 `WALK_SET="rl.reward.gait_clock=3"`. **GPU에는 둘이나 셋을 같이 올린다**(스스로 정한 것 104·105 — 처리량은 같다: 둘이면 실행 하나에 50~55분, 셋이면 74~81분. 넷을 올리면 하나일 때보다 전체가 느리다). 여러 줄기가 같은 목록을 나눠 돌릴 때는 `--share`를 붙인다(표시 파일 `out/rl/<이름>.claim` — 줄기를 멈추면 남은 표시 파일을 손으로 지운다). 학습용 모델·값 표는 설계 환경에서 `python -m sim.walk.rl_model`(→ `sim/mjcf/robot_walk_*.xml`, `sim/walk/rl/table.json`), B1 참조 표는 `python -m sim.walk.rl_ref`. 학습용 모델의 다리끼리 충돌 형상은 판정 모델에서 고른다 — 설계 형상(다리·발)이 바뀌면 `python -m sim.walk.rl_model legcol`(→ `sim/walk/rl/leg_col.json`)을 먼저 돌린다. 모든 조건에 좌우 대칭 학습(거울상 표본 — 규칙 `sim/walk/rl/mirror.py`, params `rl.symmetry`)이 걸린다. 관측·행동 항을 더하면 mirror.py에 그 항의 규칙을 넣어야 학습이 돈다 |
| 보행 연구 W2 평가 | 설계 환경에서 `python -m sim.walk.w2 models`(판정 모델 6개 → `out/sim/walk_judge_*.xml`, 20초) → `sweep`(정책 × 속도 0.10~0.45, 판정 모델) → `b0`(지금 걸음을 같은 판정 모델에서) → `robust`(조건마다 무작위 1,000회: 속도 단계 + 밀기 + 무작위화) → `push`(밀림 회복) → `turn`(제자리 돌기) → `summary`(→ `docs/reports/walk_w2/summary.json`), 그림 `python -m sim.walk.w2_figures`. 정책 하나를 걸려 보려면 `python -m sim.walk.policy out/rl/<이름> --vx 0.2`. 한 벌을 차례로 돌리는 것은 `python -m sim.walk.w2 all`, 걸음 모양 점검(좌우 차·발 기울기·몸통 기울기·팔·다리 닿음 — 한도는 params `w2.quality`)은 `python -m sim.walk.w2 quality`, 보고서 표는 `python -m sim.walk.w2_report`(→ `out/reports/walk_w2_tables.md`). 스윕과 B0는 같은 걸음을 서보 기어 백래시 0.25°로 한 번 더 돌려 폰 하중을 둘 다 적는다. 학습 환경과 CPU 시뮬이 같은 걸음을 내는지는 `tests/test_walk_w2.py`의 느린 테스트(.venv-rl 필요)가 본다 |
| 보행 연구 W3 평가·보고 | 조합(서보 구성 R3·W1·W2 × 발 flat·rocker·toe × 발 간격 83·66)은 `-m sim.walk.rl.batch w3 --seeds 1 2`로 배운다(묶음 이름 `B5_<발>[66]_<구성>`). 조합마다 `python -m sim.walk.w2 all --match "re:^B5_toe_R3_s[12]$" --tag _w3_B5_toe_R3`(11분) → `python -m sim.walk.w2 merge --tags _main _w3_… --tag _w3all --out out/reports/walk_w2_summary_w3all.json` → `python -m sim.walk.w3 table --summary <그 요약>`(→ `docs/reports/walk_w3/summary.json` — 조합 표 + 관문 G1 기준, `out/reports/walk_w3_tables.md`) → `python -m sim.walk.w3_joints`(다리 관절마다 서보 부하 + 학습 범위 밖 명령 0.60 m/s까지, 정책 42개 × 7속도 2분 → `out/reports/walk_w3_joints.json`) → `python -m sim.walk.w3_report --tag _w3all --tables <그 요약>`(→ `docs/reports/walk_w3/effects.json` — 정책마다의 값과 요인 효과, `out/reports/walk_w3_effects.md`) → `python -m sim.walk.w3_figures --tag _w3all`(→ `docs/reports/walk_w3/*.png`). **조합마다 씨앗이 2개라 조합 순위를 읽지 않는다** — 요인(서보·발·발 간격)의 차를 같은 조합 안 씨앗 분산의 95% 구간과 견준다(스스로 정한 것 106). `w3_joints`를 `w3_report`보다 먼저 돌려야 관절 값이 효과 표에 들어간다. 쪼그려 앉기 토크는 `python -m sim.walk.w3 squat` |
| 보행 개발 보고 페이지 | 사용자 요청(2026-11-15)으로 만든 Artifact — claude.ai 페이지 주소 생략 (처음에는 비공개. **2026-11-17에 보니 '링크가 있는 누구나'에게 공유된 상태라 올리면 보는 사람에게 바로 바뀐다 — 올리기 전에 사용자에게 묻는다.** W3·G1을 넣은 새 판은 `out/walk_report`에 만들어 두고 올리지 않았다). 개발 내역 + 결과 + 걷는 영상·그림. 영상은 `python -m sim.walk.video clip out/rl/<실행> --vx 0.20`·`b0 --vx 0.10`·`progress out/rl/<실행> --vx 0.20`(판정 모델에서 걸려 CAD 메시로 그린다 → `out/walk_report/vid/`), 페이지는 `python -m sim.walk.report_page --summary <요약 json> --figs <그림 폴더>` → `out/walk_report/index.html`(올릴 파일 목록 `files.json`, 로컬 확인 `preview.html`). 개발 내역·'지금까지' 숫자는 `docs/reports/walk_devlog.yaml`에 손으로 적는다. 같은 주소에 다시 올린다(`file_path` = 그 index.html, `root` = `out/walk_report`, `files` = 목록). 단계가 끝나거나 큰 결과가 나올 때마다 영상·그림을 새로 뽑아 올린다 |
| 보행 결과 보고서 페이지 | 사용자 요청(2026-11-16 — '보행 개발 보고는 보기 힘들다. B0는 무엇이고, 어떻게 설계했고, 결과는 무엇이고, 영상으로는 이렇게 확인한다를 순서대로, 씨앗 같은 말 풀이와 쓴 기법도')으로 만든 Artifact — claude.ai 페이지 주소 생략 (처음에는 비공개. **2026-11-17에 보니 링크로 공유된 상태 — 올리기 전에 사용자에게 묻는다.** W3 단계와 관문 G1 절을 넣은 새 판은 `out/walk_result`에 만들어 두고 올리지 않았다). 조건 B0~B5와 변형을 같은 네 칸(무엇인가 · 어떻게 설계했나 · 결과 · 영상으로 확인)으로, 진행한 순서대로. `python -m sim.walk.result_page` → `out/walk_result/index.html`(올릴 파일 목록 `files.json`, 로컬 확인 `preview.html`). 원본(글·모양·그림 코드)은 `web/walk_result/index.html`이고 숫자는 `{{b5r.knee030}}` 같은 자리에 W2 요약과 스윕 결과(`out/reports/walk_w2_sweep.json` — 씨앗마다의 값)에서 끼운다. `{{table:b3}}`는 단계의 결과 표, `{{clip:이름|설명}}`은 `out/walk_report/vid`에 찍어 둔 영상(없으면 `sim.walk.video clip`으로 먼저 찍는다). 같은 주소에 다시 올린다(`file_path` = 그 index.html, `root` = `out/walk_result`, `files` = 목록). W3 단계(`{{table:w3levels}}`·조합 그림)와 관문 G1 절(`{{table:w3g1}}`)의 숫자는 `docs/reports/walk_w3/summary.json`·`effects.json`에서 온다(`collect_w3`) |
| 벤치 무릎 받침 | `python -m cad.bench_holder` → `out/bench/knee_holder.stl`(서보는 받침에 나사로, 받침 손잡이를 바이스에) |
| 서보 벤치 시험 | `bench/README.md` — `python -m bench.heat·speed·backlash`(`--dry-run`이면 가짜 서보), `python -m bench.analyze`(무릎 판단 한 줄) |
| 제조사 파일 | `python -m cad.vendor fetch` / `check` |
