"""v2 크기 정하기 묶음 실행: 후보 × 씨앗을 한꺼번에 jobs개씩 학습하고, 끝나는 대로 평가한다.

    python -m sim.v2.batch --bodies ref S M L S0 --seeds 1 --jobs 3 [--iters 3000] [--tag x]

학습·평가는 학습 환경(.venv-rl)의 파이썬으로 따로 띄운다. 기록은 out/v2/logs/<실행 이름>.log, 결과는 out/v2/rl/<실행 이름>/.
이미 끝난 실행(eval.json이 있는 것)은 건너뛴다.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PY = ROOT / ".venv-rl" / "bin" / "python"
OUT = ROOT / "out" / "v2"


def _env() -> dict:
    e = dict(os.environ)
    e["PYTHONPATH"] = os.pathsep.join([str(ROOT / "hardware"), str(ROOT / "software"), str(ROOT)])
    e["MUJOCO_GL"] = "egl"
    e.pop("LD_LIBRARY_PATH", None)
    return e


def name_of(body, seed, tag):
    return f"{body}_s{seed}" + (f"_{tag}" if tag else "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bodies", nargs="+", required=True)
    ap.add_argument("--seeds", nargs="+", type=int, default=[1])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--iters", type=int, default=None)
    ap.add_argument("--tag", default=None)
    ap.add_argument("--profile", default=None, help="e = 본 학습(단계 E)의 조건")
    ap.add_argument("--no-eval", action="store_true")
    a = ap.parse_args()
    (OUT / "logs").mkdir(parents=True, exist_ok=True)
    todo = [(b, s) for s in a.seeds for b in a.bodies if not (OUT / "rl" / name_of(b, s, a.tag) / "eval.json").exists()]
    running: list = []
    t0 = time.time()

    def launch(b, s):
        nm = name_of(b, s, a.tag)
        cmd = [str(PY), "-m", "sim.v2.train", "--body", b, "--seed", str(s)] + (["--iters", str(a.iters)] if a.iters else []) + (["--tag", a.tag] if a.tag else []) + (["--profile", a.profile] if a.profile else [])
        log = open(OUT / "logs" / f"{nm}.log", "w")
        print(f"[batch {time.time() - t0:6.0f}s] 학습 시작 {nm}", flush=True)
        return {"name": nm, "proc": subprocess.Popen(cmd, cwd=ROOT, env=_env(), stdout=log, stderr=subprocess.STDOUT), "stage": "train", "log": log}

    fails = 0
    while todo or running:
        while todo and len(running) < a.jobs:
            running.append(launch(*todo.pop(0)))
        time.sleep(5)
        for r in list(running):
            rc = r["proc"].poll()
            if rc is None:
                continue
            r["log"].close()
            if rc != 0:
                fails += 1
                print(f"[batch {time.time() - t0:6.0f}s] 실패({r['stage']}) {r['name']} — out/v2/logs/{r['name']}{'_eval' if r['stage'] == 'eval' else ''}.log", flush=True)
                running.remove(r)
            elif r["stage"] == "train" and not a.no_eval:
                log = open(OUT / "logs" / f"{r['name']}_eval.log", "w")
                r.update(stage="eval", log=log, proc=subprocess.Popen([str(PY), "-m", "sim.v2.evaluate", str(OUT / "rl" / r["name"])], cwd=ROOT, env=_env(),
                                                                         stdout=log, stderr=subprocess.STDOUT))
                print(f"[batch {time.time() - t0:6.0f}s] 학습 끝, 평가 시작 {r['name']}", flush=True)
            else:
                print(f"[batch {time.time() - t0:6.0f}s] 끝 {r['name']}", flush=True)
                running.remove(r)
    print(f"[batch {time.time() - t0:6.0f}s] 모두 끝 — 실패 {fails}", flush=True)
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
