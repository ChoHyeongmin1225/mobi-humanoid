"""벤치 대본 공통: 인자, 결과 파일, 안전 정지."""
from __future__ import annotations

import argparse
import csv
import json
import os
import signal
import sys
import time
from pathlib import Path

from bench.servo_bus import MODELS, Bus

RESULTS = Path(os.environ.get("BENCH_RESULTS", Path(__file__).resolve().parent / "results"))   # 시험(테스트)은 임시 폴더로


def base_args(desc: str) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=desc)
    ap.add_argument("--model", required=True, choices=sorted(MODELS), help="sts3215 · sts3215hs · xl430")
    ap.add_argument("--port", default="/dev/ttyUSB0", help="맥은 /dev/cu.usbserial-… 또는 /dev/cu.wchusbserial…")
    ap.add_argument("--baud", type=int, default=None, help="기본: Feetech 1000000, XL430 57600")
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--label", default="", help="결과 파일 이름에 붙일 말(예: 서보 번호)")
    ap.add_argument("--echo", action="store_true", help="어댑터가 보낸 바이트를 되돌려 주면")
    ap.add_argument("--dry-run", action="store_true", help="하드웨어 없이 가짜 서보로")
    return ap


def open_bus(a) -> Bus:
    bus = Bus(a.model, a.port, a.baud, echo=a.echo, fake=a.dry_run)
    if not bus.ping(a.id):
        raise SystemExit(f"ID {a.id} 응답 없음 — 전원, 통신 속도({bus.model['baud']}), ID를 확인하세요")
    return bus


class Recorder:
    """CSV(1행 = 1표본)와 요약 JSON을 bench/results/에 쓴다."""

    def __init__(self, test: str, a, extra=""):
        RESULTS.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        tag = "_".join(x for x in (test, a.model, f"id{a.id}", a.label, extra, stamp) if x)
        self.csv_path = RESULTS / f"{tag}.csv"
        self.json_path = RESULTS / f"{tag}.json"
        self.rows = []

    def row(self, **kw):
        self.rows.append(kw)

    def save(self, summary: dict):
        if self.rows:
            keys = list(dict.fromkeys(k for r in self.rows for k in r))
            with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(self.rows)
        self.json_path.write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"결과: {self.json_path}")


def safe_stop(bus: Bus, sid: int):
    """Ctrl-C·오류 때 토크를 끈다."""
    def handler(*_):
        try:
            bus.torque(sid, False)
        finally:
            print("\n멈춤: 토크 끔")
            sys.exit(1)
    signal.signal(signal.SIGINT, handler)


def ask(msg: str, a):
    if a.dry_run:
        print(f"(가짜) {msg}")
        return ""
    return input(msg + " [Enter] ")
