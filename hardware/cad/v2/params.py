"""params/v2.yaml 읽기. 값마다 grades 표에 등급이 있어야 한다(v1 로더와 같은 규칙)."""
from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[3]
PATH = ROOT / "params" / "v2.yaml"
GRADES = ("확정", "제안", "초기값", "TBD")


def _ns(d):
    return SimpleNamespace(**{k: _ns(v) for k, v in d.items()}) if isinstance(d, dict) else d


def _leaves(d, prefix=""):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from _leaves(v, f"{prefix}{k}.")
        else:
            yield f"{prefix}{k}"


def raw(path: Path = PATH) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def load(path: Path = PATH) -> SimpleNamespace:
    d = raw(path)
    grades = d.pop("grades")
    keys = set(_leaves(d))
    missing, extra = sorted(keys - set(grades)), sorted(set(grades) - keys)
    assert not missing, f"등급이 없는 값: {missing}"
    assert not extra, f"값이 없는 등급: {extra}"
    bad = {k: g for k, g in grades.items() if g not in GRADES}
    assert not bad, f"모르는 등급: {bad}"
    P = _ns(d)
    P.grades = grades
    return P
