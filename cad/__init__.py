"""폰 얼굴 휴머노이드 CAD 패키지(build123d).

치수는 params/robot.yaml에서만 읽는다(SPEC 11장). cad/parts·cad/assemblies 코드에는
숫자를 직접 쓰지 않는다 — tests/test_no_magic_numbers.py가 검사한다.
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
