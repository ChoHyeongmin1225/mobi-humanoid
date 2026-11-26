"""디지털 트윈(SPEC 11장 4-3): 폰 화면에 얼굴을 띄운 시뮬 로봇이 앱과 같은 명령을 받아 움직인다.

    서버(행동 JSON) → 폰 앱 흉내(sim.twin.app: 얼굴·눈·입 + BLE 프레임) → 보드(펌웨어 코어, sim.sil) → 몸(MuJoCo)

- face: 화면에 그리는 얼굴(표정·눈·깜박임·입).   - app: 행동 JSON(정의서 v0: say·face·gaze·gesture·move)을 얼굴과 BLE 명령으로 바꾸는 폰 앱 흉내.
- twin: 위 셋을 묶어 대본대로 돌리고 프레임을 남긴다.   - render: 얼굴이 보이는 영상.   - server: 실시간 트윈 — 앱·PC 시험 도구가 TCP로 붙는다.
"""
