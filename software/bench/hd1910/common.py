"""HD-1910 벤치 공통: 인자, 결과 파일, 묻기, 표, 학습 모델의 값(stage_e.yaml) · 서보 표(servos.yaml)."""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import yaml

from sim.v2.fw.bus import PROTO

ROOT = Path(__file__).resolve().parents[3]
STAGE_E = ROOT / "software" / "sim" / "v2" / "stage_e.yaml"
SIZING = ROOT / "software" / "sim" / "v2" / "sizing.yaml"
SERVOS = ROOT / "software" / "firmware" / "v2" / "servos.yaml"
FW_CONFIG = ROOT / "software" / "firmware" / "v2" / "config.yaml"

# 학습 때 흔든 범위 중 stage_e.yaml에 없는 것 — software/sim/v2/task.py 사건 표(armature · joint_friction)
TRAIN_ARMATURE_SCALE = (0.8, 1.2)
TRAIN_BASE_FRICTION_SCALE = (0.7, 1.5)
FW_READ_TO_WRITE_MS = 12.0      # 펌웨어 한 주기의 서보 읽기 시작 → 목표 쓰기 끝(software/firmware/v2/README.md 일감 8, 시뮬)


def results_dir() -> Path:
    d = Path(os.environ["BENCH_RESULTS"]) if os.environ.get("BENCH_RESULTS") else ROOT / "software" / "bench" / "results" / "hd1910"
    d.mkdir(parents=True, exist_ok=True)
    return d


def base_args(desc: str, need_id: bool = True) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=desc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="USB 어댑터(리눅스 /dev/ttyUSB0 · 맥 /dev/cu.usbserial-…)")
    ap.add_argument("--baud", type=int, default=PROTO["baud"], help="기본 1000000(hd1910.yaml)")
    if need_id:
        ap.add_argument("--id", type=int, default=1, help="서보 번호(출고 1)")
    ap.add_argument("--label", default="", help="결과 파일 이름에 붙일 말")
    ap.add_argument("--timeout-ms", type=float, default=None, help="답 기다림(ms). 기본: 실물 30(USB 어댑터 지연 포함), 가짜 6(hd1910.yaml)")
    ap.add_argument("--dry-run", action="store_true", help="하드웨어 없이 가짜 서보로")
    ap.add_argument("--dry-truth", default="", help="가짜 서보의 참값 바꾸기(예: 'kt=0.58,lag_ms=4,ccw_positive=0' — fake.Truth)")
    ap.add_argument("--dry-echo", action="store_true", help="가짜 어댑터가 보낸 바이트를 되돌려 준다")
    return ap


def save(test: str, a, data: dict) -> Path:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    sid = getattr(a, "id", None)
    tag = "_".join(x for x in (test, f"id{sid}" if sid is not None else "", a.label, "dry" if a.dry_run else "", stamp) if x)
    data = {"test": test, "time": stamp, "dry_run": bool(a.dry_run), "verified": False, **data}
    if a.dry_run and getattr(a, "dry_truth", ""):
        data["dry_truth"] = a.dry_truth
    p = results_dir() / f"{tag}.json"
    k = 1
    while p.exists():
        p = results_dir() / f"{tag}_{k}.json"
        k += 1
    p.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"결과: {p}")
    return p


def latest(test: str, folder: Path | None = None):
    """그 시험의 가장 새 결과(JSON) → dict 또는 None."""
    fs = sorted((folder or results_dir()).glob(f"{test}_*.json"), key=lambda p: p.stat().st_mtime)
    return json.loads(fs[-1].read_text(encoding="utf-8")) if fs else None


def ask(port, msg: str, key: str | None = None, **kw) -> str:
    """사람에게 묻는다. 드라이런이면 가짜의 '눈'(port.observe)이 답한다."""
    if port.dry:
        ans = port.observe(key, **kw) if key else ""
        print(f"(가짜) {msg} → {ans or 'Enter'}")
        return ans or ""
    return input(f"{msg} ").strip()


def table(rows: list, head: list) -> str:
    """마크다운 표(터미널에서도 읽히게)."""
    cells = [[str(c) for c in head]] + [[_fmt(c) for c in r] for r in rows]
    w = [max(len(r[i]) for r in cells) for i in range(len(head))]
    line = lambda r: "| " + " | ".join(c.ljust(w[i]) for i, c in enumerate(r)) + " |"
    return "\n".join([line(cells[0]), "| " + " | ".join("-" * x for x in w) + " |"] + [line(r) for r in cells[1:]])


def _fmt(x) -> str:
    if isinstance(x, float):
        if x != x:
            return "—"
        return f"{x:.4g}"
    return "—" if x is None else str(x)


def assumed() -> dict:
    """학습 모델의 서보 값(stage_e.yaml 위에 sizing.yaml의 전압) — 측정과 견줄 '가정'."""
    E = yaml.safe_load(STAGE_E.read_text(encoding="utf-8"))
    Z = yaml.safe_load(SIZING.read_text(encoding="utf-8"))
    S = E["servos"]["HD1910_bam"]
    F = E["servo_model"]["friction"]
    V = float(Z["battery"]["volts"])
    lag = [int(x) * 5 for x in E["control"]["lag_steps"]]            # 물리 단계 5 ms
    kp5 = S["torque_limit"] / E["control"]["err_at_limit"]
    kp16 = S["torque_limit"] / E["control"]["gesture_err_at_limit"]
    return {"R": S["R"], "kt": S["kt"], "ke": S["ke"], "torque_limit": S["torque_limit"], "armature": S["armature"], "friction": S["friction"],
            "fr": dict(F), "load_scale": list(E["servo_model"]["load_scale"]), "volts": V, "volts_range": list(E["battery"]["volts_range"]),
            "lag_ms": lag, "kp": {5: kp5, 16: kp16}, "kd": S["kt"] * S["ke"] / S["R"]}


def stall_at(A: dict, V: float) -> float:
    return min(A["kt"] * V / A["R"], A["torque_limit"])


def servo_table() -> dict:
    """servos.yaml → {'joints': [...], 'groups': {...}, 'by_id': {id: 행}, 'by_joint': {...}}."""
    Y = yaml.safe_load(SERVOS.read_text(encoding="utf-8"))
    J = Y["joints"]
    return {"Y": Y, "joints": J, "groups": Y["groups"], "by_id": {int(r["id"]): r for r in J}, "by_joint": {r["joint"]: r for r in J}}


def ids_arg(text: str | None) -> list | None:
    """'1,2,5' · 'all'(servos.yaml 20개) → 번호 목록."""
    if not text:
        return None
    if text == "all":
        return sorted(servo_table()["by_id"])
    return [int(x) for x in text.split(",") if x.strip()]
