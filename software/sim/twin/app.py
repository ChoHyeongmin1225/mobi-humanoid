"""폰 앱 흉내 — 행동 JSON(정의서 v0)을 화면 얼굴과 BLE 명령으로 바꾼다(SPEC 6장 '행동 JSON을 BLE 명령으로'). 단계 6 앱이 할 일을 트윈 안에서 대신한다.

    {"say": "안녕! 오늘 기분 어때?", "face": {"emotion": "joy", "intensity": 0.7}, "gaze": {"target": "person:1"},
     "gesture": {"name": "wave", "side": "right"}, "move": {"type": "approach", "target": "person:1"}}

| 키      | 여기서 하는 일                                                                                   | BLE          |
| say     | 글 길이만큼 입을 움직인다(소리는 없다). 서 있고 gesture가 없으면 말하는 동안 작은 몸짓(talk)        | (GESTURE talk) |
| face    | 표정을 바꾼다(0.25초에 걸쳐)                                                                     | –            |
| gaze    | 대상(person:n)의 방향을 '카메라'로 재어 목 각도를 보낸다. 눈은 늘 대상을 가리킨다 — 고개가 따라오기 전에 눈이 먼저 간다 | GAZE(30 Hz 이하) |
| gesture | 이름 → 번호(protocol/gestures.yaml), side right·left·both                                         | GESTURE      |
| move    | approach: 대상 쪽으로 돌며 걸어가 가까워지면 멈춘다. walk: 속도 그대로. stop                        | SET_MODE·WALK·STOP |

'카메라'는 시뮬의 참값(머리 자리·방향과 사람 자리)이다 — 실제 앱에서는 앞 카메라의 사람 추적이 같은 값(화면 가운데에서 벗어난 각)을 준다.
폰과 보드 사이 지연(앱 처리 + BLE)은 latency_s만큼 늦춰 보낸다.
"""
from __future__ import annotations

import math

import numpy as np

from sim.twin.face import Face, blend, blink_amount, mouth_for, say_seconds

SIDE = {"both": 0, "right": 1, "left": 2}
EYE_RANGE_DEG = 35.0              # 화면 속 눈이 끝까지 갔을 때의 각 — 이보다 먼 대상은 눈이 끝에 붙은 채 고개가 따라간다
FACE_BLEND_S = 0.25


class App:
    def __init__(self, phone, persons=None, latency_s: float = 0.08, camera_hz: float = 30.0, auto_talk: bool = True):
        from cad.params import load
        P = load()
        self.phone = phone
        self.persons = {k: np.asarray(v, float) for k, v in (persons or {}).items()}      # "person:1" → 세계 좌표(m) — 얼굴 자리
        self.latency = float(latency_s)
        self.cam_dt = 1.0 / float(camera_hz)
        self.auto_talk = bool(auto_talk)
        self.range = {"pan": [float(v) for v in P.joint_ranges.neck_pan], "tilt": [float(v) for v in P.joint_ranges.neck_tilt]}
        self.face = Face()
        self._face_from, self._face_to, self._face_t0 = Face(), Face(), -1.0
        self.gaze = None              # {"target": "person:1"} 또는 {"pan": deg, "tilt": deg}
        self.move = None
        self.say = None               # (글, 시작 시각, 길이)
        self.queue = []               # (보낼 시각, 함수)
        self.log = []                 # (시각, 글) — 보낸 명령과 받은 알림
        self.sent_gaze = None
        self.eye = np.zeros(2)
        self.rel = None               # 마지막으로 잰 대상의 방향(머리 기준 팬·틸트 deg)
        self._next_cam = self._next_move = 0.0
        self._walking = False
        self._seen_events = 0
        self._talk_next = None
        self.gaze_speed = 0

    # ---- 행동 JSON 하나
    def behave(self, b: dict, t: float):
        """행동 JSON 하나를 받는다(서버가 보낸 것). 모르는 키는 버린다."""
        b = dict(b)
        if "face" in b:
            f = b["face"] or {}
            self._face_from, self._face_t0 = self.face, t
            self._face_to = Face(str(f.get("emotion", "neutral")), float(f.get("intensity", 0.6))).clamped()
        if "gaze" in b:
            g = b["gaze"]
            self.gaze = None if not g or g.get("target") in (None, "none") and "pan" not in g else dict(g)
            self.gaze_speed = int(g.get("speed", 0)) if g else 0
            if self.gaze is None or self.gaze.get("target") == "forward":
                self.gaze = {"pan": 0.0, "tilt": 0.0}
        if "gesture" in b and b["gesture"]:
            g = b["gesture"]
            name, side, speed = str(g["name"]), SIDE.get(str(g.get("side", "both")), 0), int(g.get("speed", 0))
            self._send(t, lambda: self.phone.gesture(name, side, speed), f"GESTURE {name} side {side}" + (f" {speed}%" if speed else ""))
        if "say" in b and b["say"]:
            text = str(b["say"])
            self.say = (text, t, say_seconds(text))
            self._talk_next = t if (self.auto_talk and not b.get("gesture") and self.say[2] >= 1.2) else None
        if "move" in b:
            mv = b["move"] or {"type": "stop"}
            kind = str(mv.get("type", "stop"))
            if kind == "stop":
                self._stop_walking(t)
                self.move = None
            else:
                self.move = dict(mv)
                self._next_move = t

    def set_mode(self, mode: str, t: float):
        """앱이 건 모드(서기·앉기·끄기). 걷기는 move가 건다."""
        m = {"stand": "STAND", "sit": "SIT", "off": "OFF", "walk": "WALK"}[mode]
        self._send(t, lambda: self.phone.set_mode(m), f"SET_MODE {mode}")

    # ---- 주기 일
    def tick(self, t: float, head_pos, head_R):
        """t: 지금 시각, head_pos·head_R: 폰(머리)의 세계 자리와 방향(열 = 화면 법선·왼쪽·위) — '카메라'가 보는 기준."""
        while self.queue and self.queue[0][0] <= t + 1e-9:
            _t, fn, text = self.queue.pop(0)
            fn()
            if text:
                self.log.append((t, text))
        for e in self.phone.events[self._seen_events:]:
            arg = e["arg"]
            self.log.append((t, f"EVENT {e['name']}" + (f" {arg & 0xFF} {('끝', '거절', '그만둠')[min(arg >> 8, 2)]}" if e["name"] == "GESTURE_DONE" else f" {arg}")))
        self._seen_events = len(self.phone.events)
        st = self.phone.states[-1] if self.phone.states else None
        if t >= self._next_cam:
            self._next_cam = t + self.cam_dt
            self._camera(t, st, np.asarray(head_pos, float), np.asarray(head_R, float))
        if self.move is not None and t >= self._next_move:
            self._next_move = t + 0.1
            self._move(t, st, np.asarray(head_pos, float))
        if self.say is not None and self._talk_next is not None and t >= self._talk_next:
            # 말하는 동안의 작은 몸짓: 서 있을 때만, 남은 말이 1초 넘을 때. 몸짓 하나가 2.8초라 3.2초마다 다시 보낸다
            if self._mode() == 2 and self.say[1] + self.say[2] - t >= 1.0:
                self._send(t, lambda: self.phone.gesture("talk", 0, 0), "GESTURE talk(말하는 동안)")
                self._talk_next = t + 3.2
            else:
                self._talk_next = None
        # 얼굴
        k = 1.0 if self._face_t0 < 0 else min(1.0, (t - self._face_t0) / FACE_BLEND_S)
        f = blend(self._face_from, self._face_to, k)
        mouth, talking = 0.0, False
        if self.say is not None:
            text, t0, T = self.say
            if t - t0 >= T:
                self.say = None
            else:
                mouth, talking = mouth_for(text, t - t0), True
        if st is not None and st["flags"] & 1:                     # 넘어졌다
            f = Face("sad", 1.0)
        self.face = Face(f.emotion, f.intensity, (float(self.eye[0]), float(self.eye[1])), blink_amount(t), mouth, talking)

    def _mode(self):
        return self.phone.states[-1]["mode"] if self.phone.states else 0

    def _send(self, t, fn, text=None):
        self.queue.append((t + self.latency, fn, text))
        self.queue.sort(key=lambda x: x[0])

    def _direction(self, target, head_pos, head_R):
        """대상의 방향(머리 기준): 팬(왼쪽 +)·틸트(숙임 +) deg, 수평 거리 m. 없는 대상이면 None."""
        p = self.persons.get(target)
        if p is None:
            return None
        v = head_R.T @ (p - head_pos)
        return math.degrees(math.atan2(v[1], v[0])), -math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]))), float(np.hypot(*(p - head_pos)[:2]))

    def _camera(self, t, st, head_pos, head_R):
        pan_m, tilt_m = (st["neck_pan"], st["neck_tilt"]) if st else (0.0, 0.0)
        g = self.gaze
        if g is None:
            self.eye *= 0.7
            self.rel = None
            return
        if "target" in g:
            d = self._direction(g["target"], head_pos, head_R)
            if d is None:
                return
            rel_pan, rel_tilt = d[0], d[1]
            want = (pan_m + rel_pan, tilt_m + rel_tilt)
        else:
            want = (float(g.get("pan", 0.0)), float(g.get("tilt", 0.0)))
            rel_pan, rel_tilt = want[0] - pan_m, want[1] - tilt_m
        self.rel = (rel_pan, rel_tilt)
        # 눈은 바로 대상을 가리킨다(고개가 가는 동안 가운데로 돌아온다)
        eye = np.clip(np.array([rel_pan, -rel_tilt]) / EYE_RANGE_DEG, -1.0, 1.0)
        self.eye += 0.6 * (eye - self.eye)
        want = (min(max(want[0], self.range["pan"][0]), self.range["pan"][1]), min(max(want[1], self.range["tilt"][0]), self.range["tilt"][1]))
        if st is None or self._mode() == 0:
            return
        if self.sent_gaze is None or abs(want[0] - self.sent_gaze[0]) > 0.5 or abs(want[1] - self.sent_gaze[1]) > 0.5:
            first = self.sent_gaze is None or abs(want[0] - self.sent_gaze[0]) > 8.0 or abs(want[1] - self.sent_gaze[1]) > 8.0
            self.sent_gaze = want
            sp = self.gaze_speed
            self._send(t, lambda w=want: self.phone.gaze(w[0], w[1], sp), f"GAZE {want[0]:+.0f}° {want[1]:+.0f}°" if first else None)

    def _stop_walking(self, t):
        if self._walking:
            self._walking = False
            self._send(t, lambda: (self.phone.walk(0.0), self.phone.stop(0)), "STOP")

    def _move(self, t, st, head_pos):
        mv = self.move
        kind = mv.get("type")
        if st is None:
            return
        if kind == "walk":
            v = (float(mv.get("vx", 0.0)), float(mv.get("vy", 0.0)), float(mv.get("wz", 0.0)))
            if not self._walking:
                self._walking = True
                self._send(t, lambda: (self.phone.set_mode("WALK"), self.phone.walk(*v)), f"WALK {v[0]:.2f} m/s {v[2]:+.2f} rad/s")
            elif mv.get("_sent") != v:
                self._send(t, lambda: self.phone.walk(*v))
            mv["_sent"] = v
            if "seconds" in mv:
                mv.setdefault("_until", t + float(mv["seconds"]))
                if t >= mv["_until"]:
                    self._stop_walking(t)
                    self.move = None
            return
        if kind == "approach":
            p = self.persons.get(mv.get("target"))
            if p is None:
                self.move = None
                return
            # 몸의 방향 기준 대상의 방향 = 목 팬(보드가 알려 준 것) + 머리 기준 방향('카메라')
            rel = self.rel[0] if (self.rel is not None and self.gaze and self.gaze.get("target") == mv.get("target")) else 0.0
            bearing = st["neck_pan"] + rel
            dist = float(np.hypot(*(p - head_pos)[:2]))
            stop_m = float(mv.get("distance", 0.45))
            if dist <= stop_m:
                self._stop_walking(t)
                self.log.append((t, f"대상까지 {dist:.2f} m — 멈춤"))
                self.move = None
                return
            wz = min(max(1.5 * math.radians(bearing), -0.8), 0.8)
            vx = float(mv.get("speed", 0.20)) * max(0.0, 1.0 - abs(bearing) / 50.0)
            if not self._walking:
                self._walking = True
                self._send(t, lambda: (self.phone.set_mode("WALK"), self.phone.walk(vx, 0.0, wz)), f"WALK(대상 쪽으로) 거리 {dist:.2f} m")
            else:
                self._send(t, lambda: self.phone.walk(vx, 0.0, wz))
            return
        self.move = None
