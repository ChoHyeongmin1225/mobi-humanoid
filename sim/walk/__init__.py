"""보행 연구(W0–W3, 브랜치 walk-rl): 사용자 문서 '넘어지듯 걷는 소형 휴머노이드 — 보행 연구·RL 설계서 v0.1'의 가상 단계.

설정은 params/walk.yaml(설계 값 params/robot.yaml은 건드리지 않는다 — W0–W3는 사양서를 바꾸지 않는다).
"""
from __future__ import annotations

import functools

import yaml

from cad import ROOT

CFG_PATH = ROOT / "params" / "walk.yaml"


@functools.lru_cache(maxsize=1)
def cfg() -> dict:
    return yaml.safe_load(CFG_PATH.read_text(encoding="utf-8"))


def robot_params():
    """params/robot.yaml을 읽고, 보행 연구가 견주는 서보(walk.yaml servos)와 서보 구성(walk.yaml options)을 메모리에서만 더한다.
    설계 값 파일은 건드리지 않는다. 같은 이름이 robot.yaml에 이미 있으면 오류(덮어쓰지 않는다)."""
    from cad.params import Node, load
    P = load()
    C = cfg()
    for name, spec in (C.get("servos") or {}).items():
        if name in P.actuators:
            raise ValueError(f"walk.yaml servos.{name}가 robot.yaml actuators에 이미 있다")
        dict.__setitem__(P.actuators, name, Node(spec, f"actuators.{name}"))
    for name, spec in (C.get("options") or {}).items():
        if name in P.stage3.options:
            raise ValueError(f"walk.yaml options.{name}가 robot.yaml stage3.options에 이미 있다")
        node = Node({k: (Node(v, f"stage3.options.{name}.{k}") if isinstance(v, dict) else v) for k, v in spec.items()}, f"stage3.options.{name}")
        dict.__setitem__(P.stage3.options, name, node)
    return P
