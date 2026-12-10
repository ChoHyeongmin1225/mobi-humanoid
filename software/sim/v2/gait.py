"""v2 본 학습(단계 E): 걸음을 숫자로 잰다 — 잣대(evaluate: 속도 · 밀림 · 서보)가 보지 않는 '어떻게 걷는가'.

    .venv-rl/bin/python -m sim.v2.gait out/v2/rl/D_s1 [--runs 128] [--name gait]

명령 여덟 가지(앞 · 뒤 · 옆 · 돌기 · 섞은 것 · 서기)마다(본 학습의 정책은 팔 · 목이 무작위 몸짓을 하는 동안의 서기 · 걷기 · 돌기도) 벌 runs개를 3초 걷게 둔 뒤 8초를 기록한다(관측 잡음과 밀기는 끄고, 벌마다 흔드는 값은 그대로).
- 따라가기: 실제 속도(앞 · 옆 · 돌기)와 명령의 차.
- 걸음: 한 발의 걸음 수(1초에), 디딤 비율, 두 발 디딤 · 두 발 뜸 비율, 발을 드는 높이(뜬 동안의 가장 높은 곳), 디딘 발의 미끄럼.
- 몸: 몸통의 앞뒤 · 좌우 기울기(평균 · 흔들림), 높이의 오르내림.
- 부드러움: 행동 변화율(다리 · 팔), 다리 관절 가속의 크기.
- 팔: 서기 자세에서 벗어난 평균과 흔들림(팔이 이상하게 벌어지거나 휘젓는지).
- 서보: 다리 관절 토크(상한 대비) · 속도(무부하 대비)의 가장 센 1% 순간.
결과는 <run>/<name>.json. 서 있으라는 명령에서는 '제자리걸음을 하는가'(걸음 수)와 '흘러가는가'(속도)를 본다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path

os.environ["WANDB_MODE"] = "disabled"
os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.utils.torch import configure_torch_backends  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.evaluate import HZ, Rig  # noqa: E402
from sim.v2.task import servo_values  # noqa: E402

COMMANDS = [("앞 0.3", (0.3, 0.0, 0.0)), ("앞 0.2", (0.2, 0.0, 0.0)), ("앞 0.1", (0.1, 0.0, 0.0)), ("뒤 0.2", (-0.2, 0.0, 0.0)), ("옆 0.15", (0.0, 0.15, 0.0)),
            ("돌기 0.8", (0.0, 0.0, 0.8)), ("앞 0.2 + 돌기 0.5", (0.2, 0.0, 0.5)), ("서기", (0.0, 0.0, 0.0))]
GESTURE_COMMANDS = [("서기", (0.0, 0.0, 0.0)), ("앞 0.2", (0.2, 0.0, 0.0)), ("돌기 0.8", (0.0, 0.0, 0.8))]      # 팔 · 목이 몸짓을 하는 동안(본 학습의 정책만)
SETTLE_S, RECORD_S = 3.0, 8.0


def _deg(x) -> float:
    return float(np.degrees(x))


def measure(run: Path, body: str, command, runs: int, device: str, seed: int, Y: dict, gesture: bool | None = None) -> dict:
    rig = Rig(run, body, command, runs, device, seed, Y, gesture=gesture)
    env = rig.env.unwrapped
    rig.env.reset()
    fell = rig.roll(SETTLE_S)
    a = rig.robot
    names = list(a.joint_names)
    leg = [i for i, j in enumerate(names) if j.split("_", 1)[-1] in sk.LEG]
    arm = [i for i, j in enumerate(names) if j.split("_", 1)[-1] in sk.ARM]
    sites = [list(a.site_names).index(s) for s in ("l_foot_site", "r_foot_site")]
    contact = env.scene.sensors["feet_ground_contact"]
    pj = [names.index(j) for j in json.loads((run / "run.json").read_text(encoding="utf-8"))["policy_joints"]]     # 행동의 관절 순서
    act_leg = [k for k, i in enumerate(pj) if i in leg]
    act_arm = [k for k, i in enumerate(pj) if i in arm]
    keep = {k: [] for k in ("v", "w", "g", "z", "on", "fz", "fv", "act", "qd", "tau", "qa")}

    def rec(_a):
        keep["v"].append(a.data.root_link_lin_vel_b[:, :2].clone())
        keep["w"].append(a.data.root_link_ang_vel_b[:, 2].clone())
        keep["g"].append(a.data.projected_gravity_b.clone())
        keep["z"].append((a.data.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2]).clone())
        keep["on"].append((contact.data.found.reshape(runs, -1)[:, :2] > 0).clone())
        keep["fz"].append((a.data.site_pos_w[:, sites, 2] - env.scene.env_origins[:, 2:3]).clone())
        keep["fv"].append(a.data.site_lin_vel_w[:, sites, :2].norm(dim=-1).clone())
        keep["act"].append(env.action_manager.action.clone())
        keep["qd"].append(a.data.joint_vel.clone())
        keep["tau"].append(a.data.qfrc_actuator.abs().clone())
        keep["qa"].append((a.data.joint_pos[:, arm] - a.data.default_joint_pos[:, arm]).clone())

    fell |= rig.roll(RECORD_S, rec)
    ok = (~fell).cpu().numpy()
    out = {"cmd": list(command), "fell": float(fell.float().mean()), "n": int(ok.sum())}
    if not ok.any():
        rig.close()
        return out
    K = {k: torch.stack(v).cpu().numpy()[:, ok] for k, v in keep.items()}        # (시간, 벌, …)
    T = K["v"].shape[0]
    sv = servo_values(body, Y)
    # ---- 따라가기
    v, w = K["v"].mean(0), K["w"].mean(0)
    out["vel"] = {"vx": float(v[:, 0].mean()), "vy": float(v[:, 1].mean()), "wz": float(w.mean()),
                  "err_xy": float(np.hypot(v[:, 0] - command[0], v[:, 1] - command[1]).mean()), "err_wz": float(np.abs(w - command[2]).mean())}
    # ---- 걸음
    on = K["on"]                                                                   # (T, 벌, 2)
    down = (on[1:] & ~on[:-1]).sum(0)                                              # 벌 · 발마다 디딘 횟수
    out["step"] = {"per_foot_hz": float(down.mean() / (T / HZ)), "stance": float(on.mean()), "double": float((on[:, :, 0] & on[:, :, 1]).mean()),
                   "flight": float((~on[:, :, 0] & ~on[:, :, 1]).mean())}
    fz, fv = K["fz"], K["fv"]
    rest = np.where(on, fz, np.nan)
    floor = np.nanmedian(rest, axis=0) if np.isfinite(rest).any() else fz.min(0)   # 디딘 동안의 발 자리 높이(벌 · 발마다)
    lift = np.where(~on, fz - floor[None], np.nan)
    peaks = []
    for e in range(on.shape[1]):                                                   # 뜬 구간마다 가장 높은 곳
        for f in range(2):
            air = ~on[:, e, f]
            edges = np.flatnonzero(np.diff(np.r_[0, air.astype(int), 0]))
            for s0, s1 in zip(edges[::2], edges[1::2]):
                if s1 - s0 >= 3:
                    peaks.append(float(np.nanmax(lift[s0:s1, e, f])))
    out["step"]["lift_mm"] = float(np.mean(peaks) * 1000) if peaks else 0.0
    out["step"]["slip_mm_s"] = float(np.nanmean(np.where(on, fv, np.nan)) * 1000) if on.any() else 0.0
    # ---- 몸
    g = K["g"]
    pitch, roll = np.arctan2(-g[..., 0], -g[..., 2]), np.arctan2(g[..., 1], -g[..., 2])
    out["trunk"] = {"pitch_mean": _deg(pitch.mean()), "pitch_sway": _deg(pitch.std(0).mean()), "roll_mean": _deg(roll.mean()), "roll_sway": _deg(roll.std(0).mean()),
                    "bob_mm": float(K["z"].std(0).mean() * 1000)}
    # ---- 부드러움
    da = np.abs(np.diff(K["act"], axis=0)) * HZ                                    # 행동 변화율(rad/s)
    acc = np.abs(np.diff(K["qd"][:, :, leg], axis=0)) * HZ
    out["smooth"] = {"leg_action_rate": float(da[:, :, act_leg].mean()), "arm_action_rate": float(da[:, :, act_arm].mean()), "leg_acc_p95": float(np.quantile(acc, 0.95))}
    # ---- 팔(서기 자세에서 벗어난 양)
    qa = K["qa"]
    arm_names = [names[i] for i in arm]
    out["arm"] = {n: {"mean": _deg(qa[:, :, k].mean()), "sway": _deg(qa[:, :, k].std(0).mean())} for k, n in enumerate(arm_names)}
    # ---- 서보(다리)
    tau, qd = K["tau"][:, :, leg], np.abs(K["qd"][:, :, leg])
    out["servo"] = {"tau_p99": float(np.quantile(tau, 0.99) / sv["limit"]), "tau_mean": float(tau.mean() / sv["limit"]), "at_limit": float((tau > 0.95 * sv["limit"]).mean()),
                    "w_p99": float(np.quantile(qd, 0.99) / sv["w0"])}
    rig.close()
    return out


def analyze(run, runs: int = 128, device: str = "cuda:0", seed: int = 11, name: str = "gait") -> dict:
    run = Path(run)
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.run_config(run)
    configure_torch_backends()
    out = {"run": run.name, "body": body, "runs": runs, "commands": {}}
    todo = [(label, cmd, None) for label, cmd in COMMANDS]
    if Y.get("task", {}).get("arms") == "gesture":             # 본 학습의 정책: 팔 · 목이 무작위 몸짓을 하는 동안에도
        todo += [(f"{label} + 몸짓", cmd, True) for label, cmd in GESTURE_COMMANDS]
    for label, cmd, gesture in todo:
        r = measure(run, body, cmd, runs, device, seed, Y, gesture)
        out["commands"][label] = r
        if r.get("vel"):
            s, t = r["step"], r["trunk"]
            print(f"[gait] {run.name} {label:16s} 속도 {r['vel']['vx']:+.2f} {r['vel']['vy']:+.2f} {r['vel']['wz']:+.2f} | 걸음 {s['per_foot_hz']:.2f}/s 디딤 {100 * s['stance']:.0f}% "
                  f"두 발 {100 * s['double']:.0f}% 뜸 {100 * s['flight']:.0f}% 발 높이 {s['lift_mm']:.0f} mm | 기울기 앞뒤 {t['pitch_mean']:+.1f}±{t['pitch_sway']:.1f}° 좌우 ±{t['roll_sway']:.1f}° "
                  f"| 행동 변화 {r['smooth']['leg_action_rate']:.2f} | 토크 {100 * r['servo']['tau_p99']:.0f}% | 넘어짐 {100 * r['fell']:.0f}%", flush=True)
        else:
            print(f"[gait] {run.name} {label}: 모두 넘어짐", flush=True)
    (run / f"{name}.json").write_text(json.dumps(out, indent=1, ensure_ascii=False), encoding="utf-8")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="+")
    ap.add_argument("--runs", type=int, default=128)
    ap.add_argument("--name", default="gait")
    a = ap.parse_args()
    for r in a.run:
        analyze(r, a.runs, name=a.name)


if __name__ == "__main__":
    main()
