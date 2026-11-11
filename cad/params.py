"""params/robot.yaml 읽기.

    from cad.params import load
    P = load()
    P.servo.body            # [28.5, 46.5, 34.0]
    P.grade("phone.render_outline")   # '초기값'

- 값은 점 표기 속성으로 읽고, 고칠 수 없다(코드가 실행 중에 치수를 바꾸지 못하게).
- 'TBD' 값은 TBD 객체가 된다. 숫자로 쓰려 하면 TBDError가 나서 실측 전 값을 몰래 쓰지 못한다.
- 등급(확정·제안·초기값·TBD)은 grades 표에서 가장 긴 접두어로 찾는다.
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

from cad import ROOT

DEFAULT_PATH = ROOT / "params" / "robot.yaml"
GRADES = ("확정", "제안", "초기값", "TBD")
REQUIRED = ("version", "project", "servo", "phone", "dummy_phone", "head", "neck", "torso", "arm",
            "leg", "foot", "mass_budget_g", "print", "grades")


class ParamsError(ValueError):
    """params 파일이 규칙에 맞지 않음."""


class TBDError(ParamsError):
    """아직 정해지지 않은(TBD) 값을 숫자로 쓰려 함."""


class TBD:
    """정해지지 않은 값. 비교·산술·형 변환을 하면 TBDError."""

    __slots__ = ("path",)

    def __init__(self, path: str):
        self.path = path

    def _fail(self, *_a, **_k):
        raise TBDError(f"{self.path} 값이 TBD입니다 — 실측하거나 정한 뒤 params/robot.yaml에 넣어야 합니다(SPEC 12장)")

    __float__ = __int__ = __index__ = __bool__ = _fail
    __add__ = __radd__ = __sub__ = __rsub__ = __mul__ = __rmul__ = _fail
    __truediv__ = __rtruediv__ = __floordiv__ = __rfloordiv__ = __pow__ = __rpow__ = _fail
    __neg__ = __pos__ = __abs__ = __round__ = _fail
    __lt__ = __le__ = __gt__ = __ge__ = _fail
    __iter__ = __len__ = __getitem__ = _fail

    def __eq__(self, other):
        return isinstance(other, TBD) and other.path == self.path

    def __hash__(self):
        return hash(("TBD", self.path))

    def __repr__(self):
        return f"TBD({self.path})"


class Node(dict):
    """읽기 전용 dict + 점 표기 속성."""

    __slots__ = ("_path",)

    def __init__(self, items, path: str):
        dict.__init__(self, items)
        object.__setattr__(self, "_path", path)

    def __getattr__(self, key):
        try:
            return self[key]
        except KeyError:
            where = f"{self._path}.{key}" if self._path else key
            raise AttributeError(f"params에 {where}가 없습니다") from None

    def _ro(self, *_a, **_k):
        raise TypeError("params는 읽기 전용입니다 — 값은 params/robot.yaml에서 고칩니다")

    __setitem__ = __delitem__ = __setattr__ = __delattr__ = _ro
    clear = pop = popitem = setdefault = update = _ro


def _wrap(value, path: str):
    if isinstance(value, dict):
        return Node({k: _wrap(v, f"{path}.{k}" if path else str(k)) for k, v in value.items()}, path)
    if isinstance(value, list):
        return tuple(_wrap(v, f"{path}[{i}]") for i, v in enumerate(value))
    if isinstance(value, str) and value.strip().upper() == "TBD":
        return TBD(path)
    return value


def _leaves(value, path: str = ""):
    """(경로, 값) — dict는 내려가고, 리스트는 한 값으로 본다."""
    if isinstance(value, dict):
        for k, v in value.items():
            yield from _leaves(v, f"{path}.{k}" if path else str(k))
    else:
        yield path, value


def _has_tbd(value) -> bool:
    if isinstance(value, TBD):
        return True
    if isinstance(value, (list, tuple)):
        return any(_has_tbd(v) for v in value)
    return False


def _check_number(path, v):
    if isinstance(v, bool):
        return
    if isinstance(v, (int, float)) and not math.isfinite(v):
        raise ParamsError(f"{path}: 유한한 숫자가 아닙니다({v})")
    if isinstance(v, (list, tuple)):
        for i, x in enumerate(v):
            _check_number(f"{path}[{i}]", x)


class Params(Node):
    """params 전체. load()가 만든다."""

    __slots__ = ("_file", "_grades")

    def __init__(self, raw: dict, file: Path):
        wrapped = _wrap(raw, "")
        Node.__init__(self, wrapped, "")
        object.__setattr__(self, "_file", Path(file))
        object.__setattr__(self, "_grades", dict(raw.get("grades") or {}))

    @property
    def file(self) -> Path:
        return self._file

    def get_path(self, dotted: str):
        """'head.magnet.d' 같은 경로로 값을 꺼낸다."""
        node = self
        for part in dotted.split("."):
            if not isinstance(node, dict) or part not in node:
                raise KeyError(dotted)
            node = node[part]
        return node

    def grade(self, dotted: str) -> str:
        """가장 긴 접두어의 등급."""
        best, best_len = None, -1
        for key, g in self._grades.items():
            if (dotted == key or dotted.startswith(key + ".")) and len(key) > best_len:
                best, best_len = g, len(key)
        if best is None:
            raise ParamsError(f"{dotted}: grades 표에 등급이 없습니다")
        return best

    def leaves(self):
        """grades를 뺀 모든 끝값 (경로, 값)."""
        for path, v in _leaves({k: v for k, v in self.items() if k != "grades"}):
            yield path, v

    def tbd_paths(self) -> list[str]:
        return [p for p, v in self.leaves() if _has_tbd(v)]


def _validate(P: Params) -> None:
    missing = [k for k in REQUIRED if k not in P]
    if missing:
        raise ParamsError(f"필수 항목이 없습니다: {', '.join(missing)}")
    for key, g in P._grades.items():
        if g not in GRADES:
            raise ParamsError(f"grades.{key}: '{g}'는 등급이 아닙니다({'·'.join(GRADES)})")
        try:
            P.get_path(key)
        except KeyError:
            raise ParamsError(f"grades.{key}: 그런 항목이 params에 없습니다(오타?)") from None
    for path, v in P.leaves():
        _check_number(path, v)
        g = P.grade(path)
        if _has_tbd(v) and g != "TBD":
            raise ParamsError(f"{path}: 값이 TBD인데 등급이 '{g}'입니다")
        if not _has_tbd(v) and g == "TBD":
            raise ParamsError(f"{path}: 값이 정해졌는데 등급이 TBD입니다 — grades를 고칩니다")
    for path in ("servo.body", "phone.envelope_max", "phone.envelope_min", "phone.s23_ultra.size", "print.bed"):
        v = P.get_path(path)
        if not (isinstance(v, tuple) and len(v) == 3 and all(isinstance(x, (int, float)) and x > 0 for x in v)):
            raise ParamsError(f"{path}: 양수 3개여야 합니다({v!r})")


def load(path: str | Path | None = None) -> Params:
    """params/robot.yaml을 읽고 검사한다."""
    file = Path(path) if path else DEFAULT_PATH
    with open(file, encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    if not isinstance(raw, dict):
        raise ParamsError(f"{file}: 최상위가 표(dict)가 아닙니다")
    P = Params(raw, file)
    _validate(P)
    return P


def is_tbd(value) -> bool:
    return _has_tbd(value)
