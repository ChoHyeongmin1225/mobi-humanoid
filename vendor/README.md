# vendor — 제조사 공식 파일

저장소에는 넣지 않는다(라이선스가 제조사 쪽이다). 받는 법:

```bash
source env.sh
python -m cad.vendor fetch   # 없는 파일만 받고 sha256 확인
python -m cad.vendor check
```

| 파일 | 출처 | 쓰는 곳 |
| --- | --- | --- |
| robotis/XL430-W250.step | ROBOTIS download.php?no=773 (XL430-W250 New STEP) | hardware/cad/parts/xl430.py 대조, 렌더 |
| robotis/XL430-W250_drawing.pdf | ROBOTIS download.php?no=772 (도면) | 구멍 지름·깊이 확인 |
| robotis/XL430_XC430_inertia.pdf | ROBOTIS download.php?no=2134 (관성, 참고용) | 단계 3 시뮬 |
| robotis/OpenCR_REVH.step | ROBOTIS-GIT/OpenCR-Hardware (REV H, 부품 포함) | params `opencr`(기판·구멍·부품 범위) — `python -m cad.bought measure` |
| pololu/…step, …pdf | Pololu #2813 자료 | 스위치 모듈 형상(`hardware/cad/parts/torso.py`), 치수 |
| seeed/seeed-studio-xiao-esp32s3-3d_model.zip | Seeed 위키 XIAO ESP32S3 자료(공식 3D 모델) | params `torso_parts.xiao` — `python -m cad.bought measure` |
| grabcad/ip2369-charging-module-1/3D_PCB1_2025-12-28.step | GrabCAD 'IP2369 charging module'(이용자가 그린 모델 — 로그인해서 손으로 받는다, `hardware/cad/vendor.py` MANUAL) | params `torso_parts.charger.model` — `python -m cad.bought measure` |

주소·sha256은 `hardware/cad/vendor.py`의 `FILES`에 있다.
