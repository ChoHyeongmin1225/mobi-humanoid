"""v2 본 학습: 학습한 걷기 정책을 보드에 올릴 꼴로 내보낸다 — 가중치 npz + 설명 json.

    .venv-rl/bin/python -m sim.v2.export out/v2/rl/D_s1_e [--out software/sim/v2/policy]

정책 = 관측 정규화((x − 평균) ÷ (표준편차 + eps)) → 선형 · ELU 3층 → 선형(행동). 보드(리눅스 쪽)에서도 같은 계산을 한다(`sim.v2.policy_net.Policy` — numpy만).
설명 json에는 관측 칸의 순서 · 관절 순서 · 서기 자세 · 행동 배율 · 주기 · 학습 조건(서보 P 값 · 지연 · 전압)이 들어 있다 — 펌웨어(단계 F)는 이 파일만 보고 입력을 채운다.

내보낸 뒤에 학습 환경에서 걷게 하며 두 가지를 대조한다(어긋나면 멈춘다):
① 같은 관측에 대해 내보낸 계산(단정밀도)의 행동 = 같은 가중치의 배정밀도 계산(1e-4 안) = 학습 환경이 GPU에서 낸 행동(5e-3 안 — GPU는 행렬 곱을
   TF32(가수 10비트)로 해서 1e-3쯤 어긋난다. 행동 1 = 0.5 rad이니 0.03°쯤이다).
② 센서 값(각속도 · 중력 방향 · 관절 각 · 속도 · 직전 행동 · 명령 · 몸짓 목표)만으로 다시 만든 관측 = 학습 환경의 관측, 그리고 '서기 자세 + 배율 × 행동' = 환경이 서보에 준 목표.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

os.environ["WANDB_MODE"] = "disabled"
os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.utils.torch import configure_torch_backends  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.evaluate import HZ, Rig, checkpoint  # noqa: E402
from sim.v2.policy_net import Policy  # noqa: E402
from sim.v2.task import gesture_joints  # noqa: E402

OBS_KO = {"base_ang_vel": "몸통 각속도(rad/s, 몸통 좌표)", "projected_gravity": "몸통 좌표에서 본 중력 방향(길이 1)", "joint_pos": "관절 각 − 서기 자세(rad)",
          "joint_vel": "관절 속도(rad/s)", "actions": "직전 행동", "command": "걷기 명령(앞 m/s · 옆 m/s · 돌기 rad/s)", "gesture": "팔 · 목의 목표 각 − 서기 자세(rad)"}
TOL = 1e-4
TOL_GPU = 5e-3          # 학습 환경(GPU, TF32 행렬 곱)과의 차 — 칸 순서가 틀리면 이보다 훨씬 크게 어긋난다


def _exact(arrs: dict, n_layers: int, obs: np.ndarray, eps: float) -> np.ndarray:
    """같은 가중치의 배정밀도 계산(기준)."""
    h = (obs.astype(np.float64) - arrs["mean"].astype(np.float64)) / (arrs["std"].astype(np.float64) + eps)
    for i in range(n_layers):
        h = h @ arrs[f"W{i}"].astype(np.float64).T + arrs[f"b{i}"].astype(np.float64)
        if i < n_layers - 1:
            h = np.where(h > 0, h, np.expm1(np.minimum(h, 0)))
    return h


def export(run, out=None, device: str = "cuda:0", seconds: float = 4.0, n: int = 16) -> Path:
    run = Path(run)
    dst = Path(out) if out else run
    dst.mkdir(parents=True, exist_ok=True)
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.run_config(run)
    ck = checkpoint(run)
    legs_only = Y.get("task", {}).get("arms") == "gesture"
    configure_torch_backends()
    rig = Rig(run, body, None, n, device, 5, Y, gesture=True if legs_only else None)      # 명령은 무작위(앞 · 옆 · 돌기) — 몸짓도 무작위
    env = rig.env.unwrapped
    om, term, robot = env.observation_manager, env.action_manager.get_term("joint_pos"), rig.robot
    names = list(robot.joint_names)
    obs_names, obs_dims = list(om.active_terms["actor"]), [int(d[0]) for d in om.group_obs_term_dim["actor"]]
    action_joints = list(term.target_names) if hasattr(term, "target_names") else list(term._target_names)
    assert action_joints == list(meta["policy_joints"]), "행동의 관절 순서가 실행 기록과 다르다"
    ges = list(gesture_joints(body, Y)) if legs_only else []
    scale = term._scale
    scale = float(scale) if not torch.is_tensor(scale) else float(scale.flatten()[0])
    # ---- 가중치
    sd = torch.load(ck, map_location="cpu", weights_only=False)["actor_state_dict"]
    arrs = {"mean": sd["obs_normalizer._mean"].numpy()[0], "std": sd["obs_normalizer._std"].numpy()[0]}
    layers = sorted({int(k.split(".")[1]) for k in sd if k.startswith("mlp.")})
    for i, k in enumerate(layers):
        arrs[f"W{i}"], arrs[f"b{i}"] = sd[f"mlp.{k}.weight"].numpy(), sd[f"mlp.{k}.bias"].numpy()
    assert arrs["mean"].shape[0] == sum(obs_dims)
    C, sv = Y["control"], meta["servo"]
    # ---- 학습 환경의 물리(CPU에서 같은 물리를 다시 만들 때 — sim.v2.cpu_walk): 서보 묶음마다의 위치 제어 · 모터 곡선 · 지연, 마찰 모델, 풀이 설정
    mo = env.sim.mj_model.opt
    floor = [g for g in range(env.sim.mj_model.ngeom) if env.sim.mj_model.geom_bodyid[g] != 0 and env.sim.mj_model.body_rootid[env.sim.mj_model.geom_bodyid[g]] == env.sim.mj_model.geom_bodyid[g]
             and env.sim.mj_model.geom_type[g] == 0] or [g for g in range(env.sim.mj_model.ngeom) if env.sim.mj_model.geom_type[g] == 0]
    cfgv = lambda a, k: float(getattr(a.cfg, k)) if getattr(a.cfg, k, None) is not None else None
    plant = {"physics_dt": float(env.physics_dt), "decimation": int(round(env.step_dt / env.physics_dt)),
             "opt": {"integrator": int(mo.integrator), "cone": int(mo.cone), "solver": int(mo.solver), "iterations": int(mo.iterations), "ls_iterations": int(mo.ls_iterations),
                     "ccd_iterations": int(mo.ccd_iterations), "impratio": float(mo.impratio)},
             "floor_friction": [float(x) for x in env.sim.mj_model.geom_friction[floor[0]]] if floor else None,
             "groups": [{"joints": list(a.target_names), "kp": cfgv(a, "stiffness"), "kd": cfgv(a, "damping"), "limit": cfgv(a, "effort_limit"), "stall": cfgv(a, "saturation_effort"),
                         "w0": cfgv(a, "velocity_limit"), "armature": cfgv(a, "armature"), "frictionloss": cfgv(a, "frictionloss"),
                         "lag_steps": [int(getattr(a.cfg, "delay_min_lag", 0)), int(getattr(a.cfg, "delay_max_lag", 0))]} for a in robot.actuators],
             "friction_model": ({**Y["servo_model"]["friction"], "load_scale": list(Y["servo_model"]["load_scale"])} if Y.get("servo_model") else None),
             "volts": sv.get("volts"), "foot_shape": Y.get("foot_shape"), "sizing_profile": meta.get("profile"), "contact": Y.get("contact"), "spread": (Y.get("servo_model") or {}).get("spread")}
    spec = {"run": run.name, "ckpt": ck.name, "body": body, "profile": meta.get("profile"), "eps": 1e-2, "activation": "elu", "layers": len(layers),
            "hidden": [int(arrs[f"b{i}"].shape[0]) for i in range(len(layers) - 1)], "obs": [[a, b] for a, b in zip(obs_names, obs_dims)],
            "obs_meaning": {k: OBS_KO.get(k, k) for k in obs_names}, "joints": names, "action_joints": action_joints, "gesture_joints": ges,
            "default_pose": [float(x) for x in robot.data.default_joint_pos[0].cpu().numpy()], "action_scale": scale, "policy_hz": HZ,
            "frame": "x 앞 · y 왼쪽 · z 위(몸통). 관절 각의 부호는 CLAUDE.md '좌표계'", "command_range": {k: list(v) for k, v in Y["train"]["command"].items() if k in ("vx", "vy", "wz")},
            "servo": {"kp_leg": sv["kp"], "kd": sv["kd"], "torque_limit": sv["limit"], "err_at_limit": C.get("err_at_limit"), "gesture_err_at_limit": C.get("gesture_err_at_limit")},
            "trained_with": {"lag_ms": [1000 * x * env.physics_dt for x in C.get("lag_steps", [])], "volts": Y.get("battery", {}).get("volts_range"),
                             "encoder_bias_rad": float(Y.get("task", {}).get("encoder_bias", 0.015)), "noise": {"gyro": 0.2, "gravity": 0.05, "joint_pos": 0.01, "joint_vel": 1.5},
                             "imu": Y.get("task", {}).get("imu"), "head_mass": Y.get("task", {}).get("head_mass")},
            "action_std": [float(x) for x in sd["distribution.std_param"].numpy().flatten()], "plant": plant}
    np.savez(dst / "policy.npz", **arrs)
    (dst / "policy.json").write_text(json.dumps(spec, ensure_ascii=False, indent=1), encoding="utf-8")
    # ---- 대조: 학습 환경에서 걷게 하며
    P = Policy(dst)
    rig.env.reset()
    obs = rig.env.get_observations()
    worst = {"action": 0.0, "action_gpu": 0.0, "obs": 0.0, "target": 0.0}
    cm = env.command_manager
    gid = [names.index(j) for j in ges]
    for _ in range(int(round(seconds * HZ))):
        with torch.no_grad():
            act = rig.policy(obs)
        x = obs["actor"] if not torch.is_tensor(obs) else obs
        xn = x.cpu().numpy()
        worst["action"] = max(worst["action"], float(np.abs(P.act(xn) - _exact(arrs, len(layers), xn, spec["eps"])).max()))
        worst["action_gpu"] = max(worst["action_gpu"], float(np.abs(P.act(xn) - act.cpu().numpy()).max()))
        d = robot.data
        gyro, grav = d.root_link_ang_vel_b, d.projected_gravity_b
        if hasattr(env, "_imu_R"):                                 # 학습 환경이 넣은 IMU 오차(달린 각 · 자이로 치우침)를 센서 값에 그대로 넣는다
            gyro = torch.einsum("nij,nj->ni", env._imu_R, gyro) + env._imu_b
            grav = torch.einsum("nij,nj->ni", env._imu_R, grav)
        mine = P.observe(gyro.cpu().numpy(), grav.cpu().numpy(), d.joint_pos_biased.cpu().numpy(), d.joint_vel.cpu().numpy(),
                         cm.get_command("twist").cpu().numpy(), (cm.get_command("gesture") + d.default_joint_pos[:, gid]).cpu().numpy() if ges else None,
                         prev=env.action_manager.action.cpu().numpy())
        worst["obs"] = max(worst["obs"], float(np.abs(mine - xn).max()))
        obs, _r, _d, _e = rig.env.step(act)
        worst["target"] = max(worst["target"], float(np.abs(P.targets(act.cpu().numpy()) - term._processed_actions.cpu().numpy()).max()))
    rig.close()
    spec["check"] = {k: float(v) for k, v in worst.items()}
    (dst / "policy.json").write_text(json.dumps(spec, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[export] {run.name} {ck.name} → {dst}/policy.npz · policy.json (관측 {sum(obs_dims)} = {' + '.join(f'{a} {b}' for a, b in zip(obs_names, obs_dims))}, 행동 {len(action_joints)})")
    print(f"[export] 대조(가장 큰 차): 행동 {worst['action']:.2e}(배정밀도 기준) · {worst['action_gpu']:.2e}(학습 환경의 GPU 계산) · 관측 {worst['obs']:.2e} · 서보 목표 {worst['target']:.2e} rad", flush=True)
    assert worst["action"] < TOL, "내보낸 정책의 단정밀도 계산이 배정밀도 기준과 다르다"
    assert worst["action_gpu"] < TOL_GPU, "내보낸 정책의 행동이 학습 신경망과 다르다"
    assert worst["obs"] < TOL, "센서 값으로 다시 만든 관측이 학습 환경의 관측과 다르다"
    assert worst["target"] < TOL, "행동 → 서보 목표 식이 학습 환경과 다르다"
    return dst / "policy.npz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    export(a.run, a.out)


if __name__ == "__main__":
    main()
