"""Mobi v2(2026-12-09 재설계 결정)의 시뮬 코드. 단계 B '크기 정하기'부터 시작한다 — docs/reports/v2_plan.md 7절.

- sizing.yaml    후보 몸의 치수·질량 어림과 서보 값
- ref_microban   잣대: 받아 둔 microban 모델(vendor/reference — 커밋하지 않음)에서 치수·질량을 잰다
- skeleton       후보 치수 → 상자로 된 MuJoCo 모델(서보가 몸통 안에 든 배치), 서기 자세, 그림
- task · train · evaluate   같은 조건의 걷기 학습과 평가(mjlab — .venv-rl)
"""
