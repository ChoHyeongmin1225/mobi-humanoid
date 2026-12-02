# app

안드로이드 최소 앱(BLE 연결, 얼굴, 서버 연결). 단계 6, 별도 설계서로 넘긴다.

- `gen/BleProtocol.kt` — BLE 상수(UUID·메시지 번호·모드·알림·제스처 번호). `python -m sim.sil.gen`이 `software/protocol/ble.yaml`·`gestures.yaml`에서 만든다(손으로 고치지 않는다).
- **앱을 만들 때 쓸 수 있는 것(단계 4-3)** — 실물 없이 디지털 트윈에 붙여 볼 수 있다.
  - `python -m sim.twin.server` — 실시간 트윈. 프레임 포트(기본 47600)에 BLE cmd 특성에 쓰는 것과 같은 프레임을 UART 틀(`[AA][55][길이][프레임][CRC-16]`)로 쓰면 시뮬 로봇이 움직이고,
    STATE·EVENT·INFO가 같은 틀로 돌아온다(실물 OpenCR의 USB 시리얼에 흐르는 것과 같다). 브라우저로 보기 포트(47602)를 열면 지금 모습이 보인다.
  - `software/sim/twin/app.py` — 앱이 할 일을 파이썬으로 흉내 낸 것: 행동 JSON(say·face·gaze·gesture·move)을 얼굴과 BLE 명령으로 바꾼다. 눈이 먼저 가고 고개가 따라가는 시선, 말하는 동안의 작은 몸짓,
    대상에게 걸어가기의 기준 구현으로 볼 수 있다. 얼굴 그림(`software/sim/twin/face.py`)과 표정 이름은 자리값이다.
