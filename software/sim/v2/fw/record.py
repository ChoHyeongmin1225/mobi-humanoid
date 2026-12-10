"""펌웨어 묶음 시험이 잰 값을 지금 보드의 정책으로 모은다 — 시험을 그대로 돌리고(harness.note), 값만 json으로.

    python -m sim.v2.fw.record                    # → docs/reports/v2_robust/firmware.json
    python -m sim.v2.fw.record --out <json>       # 다른 곳에(옛 정책을 견줄 때 등)

시험이 하나라도 실패하면 아무것도 쓰지 않는다. 숫자는 시험의 print와 같은 값이고, README의 'Firmware in the loop'와
견고성 보고서(v2_robust.md 7절)가 이 파일을 읽는다(tests/test_v2_readme.py · test_v2_walk.py가 대조).
정책을 바꾸면: sim.v2.export → sim.v2.fw.gen → 이 명령.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

from sim.v2.fw import harness

ROOT = Path(__file__).resolve().parents[4]
OUT = ROOT / "docs" / "reports" / "v2_robust" / "firmware.json"
TESTS = ("tests/test_v2_fw_policy.py", "tests/test_v2_fw_imu.py", "tests/test_v2_fw_servo.py", "tests/test_v2_fw_robot.py")
MODEL = ROOT / "software" / "sim" / "v2" / "model_cad.json"


def run(out: Path = OUT) -> dict:
    spec = json.loads((harness.POLICY / "policy.json").read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory() as td:
        notes = Path(td) / "notes.json"
        env = dict(os.environ, **{harness.NOTES: str(notes)})
        r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", *TESTS], cwd=ROOT, env=env)
        if r.returncode != 0:
            raise SystemExit(f"펌웨어 시험 실패(종료 코드 {r.returncode}) — 쓰지 않았다")
        values = json.loads(notes.read_text(encoding="utf-8"))
    D = {"policy": spec["run"], "ckpt": spec.get("ckpt"), "model_mass_kg": json.loads(MODEL.read_text(encoding="utf-8"))["total_mass"],
         "policy_ms": harness.config()["sim"]["policy_ms"], "tests": list(TESTS), "values": dict(sorted(values.items()))}
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(D, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{out.relative_to(ROOT) if out.is_relative_to(ROOT) else out}: 정책 {D['policy']}, 값 {len(values)}개")
    return D


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    run(a.out.resolve())


if __name__ == "__main__":
    main()
