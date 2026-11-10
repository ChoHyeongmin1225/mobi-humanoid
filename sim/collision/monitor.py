"""obb.yaml만으로 도는 자기 충돌 감시(펌웨어 판정의 파이썬 기준 구현 — 단계 4 C 코드의 시험 기준).

    from sim.collision.monitor import Monitor
    mon = Monitor()                       # sim/collision/obb.yaml
    mon.check({"l_knee": 110, ...})       # → [] 이면 통과, 아니면 막는 쌍 번호

순서(펌웨어와 같게): 관절 범위 → 정운동학(chain) → 감시 쌍마다 굵은 상자 둘을 여유/2씩 부풀려 분리축 검사 → 겹치면
그 쌍의 고운 요소 쌍마다 'and 상자 모두 겹침 그리고 union 상자 하나라도 겹침'이면 막는다.
"""
from __future__ import annotations

import math

import numpy as np
import yaml

from cad import ROOT
from sim.collision import obb as ob

PATH = ROOT / "sim" / "collision" / "obb.yaml"


def _rot(axis, deg):
    if axis < 0:
        return np.eye(3)
    return ob._rot(int(axis), float(deg))


def _rodrigues(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


class Monitor:
    def __init__(self, path=PATH):
        Y = yaml.safe_load(open(path, encoding="utf-8"))
        self.Y = Y
        self.chain = Y["chain"]
        self.index = {c["link"]: i for i, c in enumerate(self.chain)}
        self.boxes = Y["boxes"]
        self.pairs = Y["pairs"]

        def obbs(rows):
            return [(np.array(r[:3]), _rot(r[6], r[7]), np.array(r[3:6])) for r in rows]
        self.fine = [[(obbs(e["and"]), obbs(e.get("union", e["and"]))) for e in b["fine"]] for b in self.boxes]
        self.ranges = {c["joint"]: c["range_deg"] for c in self.chain if c["joint"]}

    def fk(self, angles: dict) -> dict:
        """링크마다 (위치 mm, 회전) — base_link 기준."""
        out = {}
        for c in self.chain:
            if c["parent"] is None:
                out[c["link"]] = (np.zeros(3), np.eye(3))
                continue
            p, R = out[c["parent"]]
            q = math.radians(angles.get(c["joint"], 0.0)) if c["joint"] else 0.0
            Rj = _rodrigues(c["axis"], q) if c["joint"] else np.eye(3)
            out[c["link"]] = (p + R @ np.array(c["origin_mm"]), R @ Rj)
        return out

    def out_of_range(self, angles: dict) -> list:
        return [j for j, v in angles.items() if j in self.ranges and
                not (self.ranges[j][0] - 1e-6 <= v <= self.ranges[j][1] + 1e-6)]

    @staticmethod
    def _ov(A, B, margin):
        (ca, Ra, ha), (cb, Rb, hb) = A, B
        return bool(ob.sat_overlap(ca[None], Ra[None], ha[None], cb[None], Rb[None], hb[None], margin)[0])

    def check(self, angles: dict) -> list:
        """막는 감시 쌍 번호 목록(범위 밖이면 [-1])."""
        if self.out_of_range(angles):
            return [-1]
        T = self.fk(angles)

        def world(link, c, R, h):
            p, Q = T[link]
            return p + Q @ c, Q @ R, h
        hit = []
        for k, (a, b, mg) in enumerate(self.pairs):
            A, B = self.boxes[a], self.boxes[b]
            wa = world(A["link"], np.array(A["c"]), np.eye(3), np.array(A["h"]))
            wb = world(B["link"], np.array(B["c"]), np.eye(3), np.array(B["h"]))
            if not self._ov(wa, wb, mg):
                continue
            for ea_and, ea_un in self.fine[a]:
                for eb_and, eb_un in self.fine[b]:
                    if not all(self._ov(world(A["link"], *x), world(B["link"], *y), mg) for x in ea_and for y in eb_and):
                        continue
                    if any(self._ov(world(A["link"], *x), world(B["link"], *y), mg) for x in ea_un for y in eb_un):
                        hit.append(k)
                        break
                else:
                    continue
                break
        return hit
