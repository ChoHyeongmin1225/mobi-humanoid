# 단계 2 검사 결과(자동 생성)

`python -m cad.stage2`가 만든 표다. 손으로 고치지 않는다. 설명은 [stage2.md](stage2.md).

## 1. 크기

| 항목 | 값(mm) | 기준 | 차이 |
| --- | --- | --- | --- |
| 키(발바닥 ~ 머리 끝) | 434.9 | 허용 410~435 | 안 |
| 머리 폭 × 높이 | 182.6 × 92.0 | 시작값 182.6 × 92 | +0.0 × +0.0 |
| 몸통 깊이 × 폭 × 높이 | 76.4 × 108.8 × 101.0 | 최대 80 × 110 × 120 | |
| 어깨 바깥 폭(피치 출력면 사이) | 183.0 | 183(187까지) | |
| 팔 바깥 끝 사이 | 252.5 | 그림 약 258 | |
| 고관절 피치 축 높이 | 173.0 | 그림 161 | +7.5% |
| 골반 아랫면(요 혼 면) 높이 | 205.5 | 그림 가랑이 182 | |
| 허벅지 · 정강이 · 발목 높이 | 61 · 72 · 40 | 시작값 70 · 70 · 35 | |
| 고관절 롤 축 − 피치 축 높이 | 7.0 | 교차 목표 0 | |
| 목(몸통 윗면 ~ 머리 아랫면) | 36.4 | 36.4 | |

## 2. OpenCR 배치 비교(같은 고관절 구조, 키 435 안)

| 배치 | 몸통 폭 | 몸통 높이 | 골반 아래(요 혼 ~ 피치 축) | 키 | 고관절 롤 바깥 최대 | 막는 것 |
| --- | --- | --- | --- | --- | --- | --- |
| 가로(105 = 좌우) | 108.8 | 101.0 | 32.5 | 434.9 | 45° | 범위 끝까지 안 닿음 |
| 세로(75 = 좌우) | 97.3 | 109.6 | 24.0 | 435.0 | 13° | l_hip_roll_servo–l_hip_yaw_link |

## 3. 관절 범위 간섭(부품 기본 형상, 다른 관절 0°)

범위 끝 너머 5°(기구 정지턱 자리)까지 돌려 처음 닿는 각도. 영점 자세 접촉: 없음.

| 관절 | 방향 | 범위 끝 | 처음 닿음 | 범위 안? | 무엇과 | 구분 |
| --- | --- | --- | --- | --- | --- | --- |
| neck_pan | + | +90° | — |  |  |  |
| neck_pan | - | -90° | — |  |  |  |
| neck_tilt | + | +20° | — |  |  |  |
| neck_tilt | - | -50° | — |  |  |  |
| l_shoulder_pitch | + | +60° | — |  |  |  |
| l_shoulder_pitch | - | -180° | — |  |  |  |
| l_shoulder_roll | + | +160° | — |  |  |  |
| l_shoulder_roll | - | -5° | — |  |  |  |
| l_elbow | + | +20° | — |  |  |  |
| l_elbow | - | -100° | -22° | 예 | l_forearm–l_thigh | 팔이 닿음 |
| r_shoulder_pitch | + | +60° | — |  |  |  |
| r_shoulder_pitch | - | -180° | — |  |  |  |
| r_shoulder_roll | + | +5° | — |  |  |  |
| r_shoulder_roll | - | -160° | — |  |  |  |
| r_elbow | + | +100° | +22° | 예 | r_forearm–r_thigh | 팔이 닿음 |
| r_elbow | - | -20° | — |  |  |  |
| l_hip_yaw | + | +30° | — |  |  |  |
| l_hip_yaw | - | -30° | -35° |  | l_foot–r_foot | 다리끼리 |
| l_hip_roll | + | +45° | +29° | 예 | l_forearm–l_thigh | 팔이 닿음 |
| l_hip_roll | - | -20° | -8° | 예 | l_foot–r_foot | 다리끼리 |
| l_hip_pitch | + | +30° | — |  |  |  |
| l_hip_pitch | - | -90° | — |  |  |  |
| l_knee | + | +120° | +105° | 예 | l_ankle_link–l_hip_roll_servo | 같은 사슬 |
| l_ankle_pitch | + | +60° | — |  |  |  |
| l_ankle_pitch | - | -45° | -48° |  | l_foot–l_shin | 같은 사슬 |
| l_ankle_roll | + | +30° | — |  |  |  |
| l_ankle_roll | - | -30° | — |  |  |  |
| r_hip_yaw | + | +30° | +35° |  | l_foot–r_foot | 다리끼리 |
| r_hip_yaw | - | -30° | — |  |  |  |
| r_hip_roll | + | +20° | +8° | 예 | l_foot–r_foot | 다리끼리 |
| r_hip_roll | - | -45° | -29° | 예 | r_forearm–r_thigh | 팔이 닿음 |
| r_hip_pitch | + | +30° | — |  |  |  |
| r_hip_pitch | - | -90° | — |  |  |  |
| r_knee | + | +120° | +105° | 예 | r_ankle_link–r_hip_roll_servo | 같은 사슬 |
| r_ankle_pitch | + | +60° | — |  |  |  |
| r_ankle_pitch | - | -45° | -48° |  | r_foot–r_shin | 같은 사슬 |
| r_ankle_roll | + | +30° | — |  |  |  |
| r_ankle_roll | - | -30° | — |  |  |  |
| r_elbow (맥락 {'r_shoulder_pitch': -90}) | + | +100° | +99° | 예 | neck_bracket–r_forearm, torso_front–r_forearm, torso_top–r_forearm | 팔이 닿음 |
| r_elbow (맥락 {'r_shoulder_pitch': -90}) | - | -20° | — |  |  |  |
| l_elbow (맥락 {'l_shoulder_pitch': -90}) | + | +20° | — |  |  |  |
| l_elbow (맥락 {'l_shoulder_pitch': -90}) | - | -100° | -99° | 예 | l_forearm–neck_bracket, torso_front–l_forearm, torso_top–l_forearm | 팔이 닿음 |

## 4. 무릎 최대 각도와 고관절 피치

| 다리 | 고관절 피치 | 무릎 최대(같은 다리 안 접촉 전) |
| --- | --- | --- |
| l | +0° | +105° |
| l | -10° | +112° |
| l | -20° | +119° |
| l | -25° | 120° 이상 |
| l | -30° | 120° 이상 |
| r | +0° | +105° |
| r | -10° | +112° |
| r | -20° | +119° |
| r | -25° | 120° 이상 |
| r | -30° | 120° 이상 |

## 5. 자세별 접촉

| 자세 | 접촉 |
| --- | --- |
| squat | 없음 |
| squat_deep | l_ankle_pitch_servo–l_hip_pitch_servo, l_ankle_pitch_servo–l_hip_roll_link, r_ankle_pitch_servo–r_hip_pitch_servo, r_ankle_pitch_servo–r_hip_roll_link |
| step_swing | 없음 |
| turn_same | 없음 |
| turn_inward | l_ankle_link–r_ankle_link, l_ankle_link–r_ankle_roll_servo, l_ankle_roll_idler–r_ankle_roll_idler, l_ankle_roll_idler–r_ankle_roll_servo, l_ankle_roll_idler–r_foot, l_ankle_roll_servo–r_ankle_link, l_ankle_roll_servo–r_ankle_roll_idler, l_ankle_roll_servo–r_ankle_roll_servo, l_ankle_roll_servo–r_foot, l_foot_pad–r_foot, l_foot_pad–r_foot_pad, l_foot–r_ankle_roll_idler, l_foot–r_ankle_roll_servo, l_foot–r_foot, l_foot–r_foot_pad, l_shin–r_shin |
| turn_outward | l_hip_roll_idler–r_hip_roll_idler, l_hip_roll_idler–r_hip_roll_servo, l_hip_roll_idler–r_hip_yaw_link, l_hip_roll_link–r_hip_roll_link, l_hip_roll_link–r_hip_roll_servo, l_hip_roll_servo–r_hip_roll_idler, l_hip_roll_servo–r_hip_roll_link, l_hip_roll_servo–r_hip_roll_servo, l_hip_roll_servo–r_hip_yaw_link, l_hip_yaw_link–r_hip_roll_idler, l_hip_yaw_link–r_hip_roll_servo, l_hip_yaw_link–r_hip_yaw_link |
| roll_in_both | l_foot_pad–r_foot, l_foot_pad–r_foot_pad, l_foot–r_foot, l_foot–r_foot_pad |
| arms_forward | 없음 |
| arms_up | 없음 |
| arms_side | 없음 |
| hug | l_forearm–neck_bracket, neck_bracket–r_forearm, torso_front–l_forearm, torso_front–r_forearm, torso_top–l_forearm, torso_top–r_forearm |
| wave | 없음 |
| look_up_turn | 없음 |

## 6. CAD 정밀 간섭(영점 + 관절마다 범위 양 끝)

겹친 부피 1.0 mm³ 넘는 쌍. 영점 자세: 없음.

| 자세 | 부품 | 부품 | 겹친 부피(mm³) | 구분 |
| --- | --- | --- | --- | --- |
| l_elbow -100 | l_forearm | torso_back | 1640.3 | 팔이 닿음 |
| l_elbow -100 | l_forearm | torso_front | 3745.0 | 팔이 닿음 |
| l_elbow -100 | l_forearm | opencr | 4327.8 | 팔이 닿음 |
| l_elbow -100 | l_forearm | battery | 893.8 | 팔이 닿음 |
| l_elbow -100 | l_forearm | xiao | 5.0 | 팔이 닿음 |
| l_elbow -100 | l_forearm | electronics_misc | 5.8 | 팔이 닿음 |
| l_elbow -100 | l_forearm | l_hip_yaw_servo | 23927.9 | 팔이 닿음 |
| r_elbow +100 | r_forearm | torso_back | 1640.3 | 팔이 닿음 |
| r_elbow +100 | r_forearm | torso_front | 3745.0 | 팔이 닿음 |
| r_elbow +100 | r_forearm | opencr | 4327.8 | 팔이 닿음 |
| r_elbow +100 | r_forearm | keepout_uart_xiao | 213.8 | 팔이 닿음 |
| r_elbow +100 | r_forearm | battery | 893.8 | 팔이 닿음 |
| r_elbow +100 | r_forearm | power_hub | 818.6 | 팔이 닿음 |
| r_elbow +100 | r_forearm | keepout_hub_ports | 1692.1 | 팔이 닿음 |
| r_elbow +100 | r_forearm | electronics_misc | 5.8 | 팔이 닿음 |
| r_elbow +100 | r_forearm | r_hip_yaw_servo | 23927.9 | 팔이 닿음 |
| l_hip_roll -20 | r_thigh | l_shin | 222.6 | 다리끼리 |
| l_hip_roll -20 | l_shin | r_shin | 143.4 | 다리끼리 |
| l_hip_roll -20 | l_shin | r_ankle_pitch_servo | 1638.1 | 다리끼리 |
| l_hip_roll -20 | r_shin | l_ankle_link | 173.8 | 다리끼리 |
| l_hip_roll -20 | r_shin | l_ankle_pitch_servo | 2366.1 | 다리끼리 |
| l_hip_roll -20 | l_ankle_link | r_ankle_link | 1661.7 | 다리끼리 |
| l_hip_roll -20 | l_ankle_link | r_ankle_pitch_servo | 1401.7 | 다리끼리 |
| l_hip_roll -20 | l_ankle_link | r_ankle_roll_servo | 2640.4 | 다리끼리 |
| l_hip_roll -20 | r_ankle_link | l_foot | 72.8 | 다리끼리 |
| l_hip_roll -20 | r_ankle_link | l_ankle_roll_servo | 3509.9 | 다리끼리 |
| l_hip_roll -20 | l_foot | r_foot | 348.0 | 다리끼리 |
| l_hip_roll -20 | l_foot | r_ankle_roll_servo | 25.9 | 다리끼리 |
| l_hip_roll -20 | r_foot | l_foot_pad | 698.7 | 다리끼리 |
| l_hip_roll -20 | l_ankle_pitch_servo | r_ankle_pitch_servo | 8765.2 | 다리끼리 |
| l_hip_roll -20 | l_ankle_roll_servo | r_ankle_roll_servo | 591.3 | 다리끼리 |
| l_hip_roll +45 | l_thigh | l_forearm | 1076.5 | 팔이 닿음 |
| l_hip_roll +45 | l_shin | l_forearm | 2264.5 | 팔이 닿음 |
| l_hip_roll +45 | l_forearm | l_knee_servo | 4324.8 | 팔이 닿음 |
| l_knee +120 | l_hip_yaw_link | l_ankle_link | 1.7 | 같은 사슬 |
| l_knee +120 | l_hip_roll_link | l_ankle_link | 74.0 | 같은 사슬 |
| l_knee +120 | l_hip_roll_link | l_ankle_pitch_servo | 872.2 | 같은 사슬 |
| l_knee +120 | l_ankle_link | l_hip_roll_servo | 904.4 | 같은 사슬 |
| l_knee +120 | l_hip_roll_servo | l_ankle_pitch_servo | 6735.8 | 같은 사슬 |
| r_hip_roll -45 | r_thigh | r_forearm | 1076.5 | 팔이 닿음 |
| r_hip_roll -45 | r_shin | r_forearm | 2264.5 | 팔이 닿음 |
| r_hip_roll -45 | r_forearm | r_knee_servo | 4344.7 | 팔이 닿음 |
| r_hip_roll +20 | l_thigh | r_shin | 222.6 | 다리끼리 |
| r_hip_roll +20 | l_shin | r_shin | 143.4 | 다리끼리 |
| r_hip_roll +20 | l_shin | r_ankle_link | 173.8 | 다리끼리 |
| r_hip_roll +20 | l_shin | r_ankle_pitch_servo | 2366.1 | 다리끼리 |
| r_hip_roll +20 | r_shin | l_ankle_pitch_servo | 1638.1 | 다리끼리 |
| r_hip_roll +20 | l_ankle_link | r_ankle_link | 1661.7 | 다리끼리 |
| r_hip_roll +20 | l_ankle_link | r_foot | 72.8 | 다리끼리 |
| r_hip_roll +20 | l_ankle_link | r_ankle_roll_servo | 3509.9 | 다리끼리 |
| r_hip_roll +20 | r_ankle_link | l_ankle_pitch_servo | 1401.7 | 다리끼리 |
| r_hip_roll +20 | r_ankle_link | l_ankle_roll_servo | 2640.4 | 다리끼리 |
| r_hip_roll +20 | l_foot | r_foot | 348.0 | 다리끼리 |
| r_hip_roll +20 | l_foot | r_foot_pad | 698.7 | 다리끼리 |
| r_hip_roll +20 | r_foot | l_ankle_roll_servo | 25.9 | 다리끼리 |
| r_hip_roll +20 | l_ankle_pitch_servo | r_ankle_pitch_servo | 8765.2 | 다리끼리 |
| r_hip_roll +20 | l_ankle_roll_servo | r_ankle_roll_servo | 591.3 | 다리끼리 |
| r_knee +120 | r_hip_yaw_link | r_ankle_link | 1.7 | 같은 사슬 |
| r_knee +120 | r_hip_roll_link | r_ankle_link | 74.0 | 같은 사슬 |
| r_knee +120 | r_hip_roll_link | r_ankle_pitch_servo | 856.2 | 같은 사슬 |
| r_knee +120 | r_ankle_link | r_hip_roll_servo | 904.4 | 같은 사슬 |
| r_knee +120 | r_hip_roll_servo | r_ankle_pitch_servo | 6735.8 | 같은 사슬 |

## 7. 출력 검사(왼쪽·가운데 부품, 오른쪽은 거울상)

베드 240 × 190 × 200. 오버행 = 수평에서 45° 넘게 누운 아랫면(베드 면 제외). 짧은 폭 20 mm 이하는 다리 놓기로, 그보다 넓으면 서포트 필요로 센다.

| 부품 | 출력 방향(위) | 크기 | 베드 | 벽 두께 최소 / 하위 1% (기준) | 다리 놓기 mm² | 서포트 mm²(폭) |
| --- | --- | --- | --- | --- | --- | --- |
| l_hip_yaw_link | +y | 75 × 38 × 25 | 통과 | 2.03 / 2.44 (2.4) | 0 | 0 |
| l_hip_roll_link | -z | 75 × 35 × 46 | 통과 | 1.60 / 1.87 (2.4) | 139 | 0 |
| l_thigh | +x | 86 × 45 × 25 | 통과 | 2.16 / 2.36 (2.4) | 1175 | 0 |
| l_shin | -z | 51 × 44 × 102 | 통과 | 1.71 / 1.87 (2.4) | 26 | 1974 (44) |
| l_ankle_link | +y | 74 × 46 × 35 | 통과 | 1.60 / 2.00 (2.4) | 61 | 0 |
| l_foot | +z | 100 × 60 × 50 | 통과 | 2.06 / 2.33 (1.6) | 0 | 0 |
| l_shoulder | -z | 28 × 32 × 46 | 통과 | 1.60 / 2.00 (2.4) | 39 | 0 |
| l_upper_arm | +y | 44 × 95 × 25 | 통과 | 2.03 / 2.37 (2.4) | 0 | 0 |
| l_forearm | +z | 40 × 34 × 99 | 통과 | 1.60 / 2.00 (1.2) | 264 | 0 |
| neck_bracket | +z | 52 × 34 × 29 | 통과 | 1.60 / 2.00 (2.4) | 0 | 0 |
| head_tray | +x | 92 × 183 × 9 | 통과 | 1.18 / 1.20 (1.2) | 0 | 0 |
| head_bezel | -x | 92 × 183 × 10 | 통과 | 1.18 / 1.19 (1.2) | 16 | 0 |
| head_tilt_bracket | +x | 53 × 44 × 26 | 통과 | 2.02 / 2.36 (2.4) | 0 | 0 |
| torso_back | +z | 38 × 165 × 99 | 통과 | 1.60 / 1.60 (1.2) | 421 | 0 |
| torso_front | +z | 38 × 165 × 99 | 통과 | 1.60 / 1.60 (1.2) | 436 | 0 |
| torso_top | +z | 76 × 109 × 2 | 통과 | 1.60 / 1.60 (1.2) | 0 | 0 |

## 8. 질량(g)

| 묶음 | 추정 | 예산 |
| --- | --- | --- |
| 서보 20 | 1144 | 1144 |
| 머리(폰 + 트레이·앞 테·틸트 브래킷·자석) | 303 | 310 |
| 배터리 | 170 | 170 |
| 전장·배선(OpenCR, XIAO·허브, 몸통·팔다리 배선) | 180 | 180 |
| 나머지 출력물 | 477 | 500 |
| 합 | 2274 | 상한 2400 |

무게중심(영점 자세, base 기준): x +3.1, y -0.4, z +40.7 mm. 출력 부품은 CAD 부피 × PLA 1.24 g/cm³ × 채움 비율(print.fill).

## 9. 파일

- 출력용 STL(출력 방향, 베드 위): `out/stage2/stl/*.stl` · 조립 위치 STEP: `out/stage2/step/*.step` (다시 만들면 생김)
- MJCF(부품 기본 형상 충돌, 질량): `sim/mjcf/robot_stage2.xml`
- 그림: [robot](stage2/robot.png), [leg](stage2/leg.png), [arm](stage2/arm.png), [head](stage2/head.png), [torso](stage2/torso.png), [poses](stage2/poses.png)
