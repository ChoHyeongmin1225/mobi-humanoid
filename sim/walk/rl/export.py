"""학습한 정책을 설계 환경(.venv — torch 없음)이 읽는 꼴로 내보낸다: 가중치 npz + 설명 json.

    .venv-rl/bin/python -m sim.walk.rl.export out/rl/B3_flat_R3_s1 [--ckpt model_1499.pt]

정책 = 관측 정규화((x − 평균) ÷ (표준편차 + eps)) → 선형·ELU 3층 → 선형(행동 평균). OpenCR에서도 같은 계산을 한다.
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np
import torch

from sim.walk.rl.env import walk_yaml
from sim.walk.rl.mdp import COM_H, STAND_CMD, WZ_ARM
from sim.walk.rl.robot import HERE, POLICY_JOINTS, TABLE

NJ = len(POLICY_JOINTS)
OBS = (("gyro", 3, 1.0), ("gravity", 3, 1.0), ("joint_pos", NJ, 1.0), ("joint_vel", NJ, 0.1), ("action", NJ + 1, 1.0), ("action_prev", NJ + 1, 1.0),
       ("command", 3, 1.0), ("phase", 2, 1.0), ("capture", 4, 10.0))      # 이름, 크기, 배율 — sim/walk/rl/env.py의 행위자 관측 순서. 행동 = 관절 NJ + 걸음 주기 1


def latest(run: Path) -> Path:
    cks = sorted(run.glob("model_*.pt"), key=lambda p: int(re.findall(r"\d+", p.name)[-1]))
    return cks[-1]


def export(run: Path, ckpt: str | None = None, out: Path | None = None) -> Path:
    """out을 주면 정책 파일을 실행 폴더가 아니라 그 폴더에 쓴다(중간 저장본을 따로 내보낼 때 — 마지막 정책 파일을 덮어쓰지 않게)."""
    run = Path(run)
    ck = run / ckpt if ckpt else latest(run)
    dst = Path(out) if out else run
    dst.mkdir(parents=True, exist_ok=True)
    sd = torch.load(ck, map_location="cpu", weights_only=False)["actor_state_dict"]
    arrs = {"mean": sd["obs_normalizer._mean"].numpy()[0], "std": sd["obs_normalizer._std"].numpy()[0]}
    layers = sorted({int(k.split(".")[1]) for k in sd if k.startswith("mlp.")})
    for n, i in enumerate(layers):
        arrs[f"W{n}"], arrs[f"b{n}"] = sd[f"mlp.{i}.weight"].numpy(), sd[f"mlp.{i}.bias"].numpy()
    assert arrs["mean"].shape[0] == sum(o[1] for o in OBS)
    R = walk_yaml()["rl"]
    cond, foot, option = run.name.split("_")[:3]
    wj = run / "walk.json"                                   # 학습 때의 환경 설정(sim/walk/rl/train.py가 적는다)
    env = json.loads(wj.read_text(encoding="utf-8")) if wj.exists() else {}
    spec = {"run": run.name, "ckpt": ck.name, "cond": cond, "foot": foot, "option": option, "eps": 1e-2, "activation": "elu", "layers": len(layers),
            "obs": [list(o) for o in OBS], "policy_joints": list(POLICY_JOINTS), "action_joints": list(POLICY_JOINTS), "action_scale": R["action_scale"],
            "rate_limit": env.get("rate_limit", R["action_rate_limit"]), "period_range": R["period_range"], "wz_arm": WZ_ARM, "stand_cmd": STAND_CMD, "com_h": COM_H,
            "default_pose": TABLE["default_pose"], "policy_hz": R["policy_hz"], "dt": R["dt"], "leg_m": TABLE["leg_m"], "human": TABLE["human"],
            "servo_set": env.get("servo_set"), "hip_roll_scale": env.get("hip_roll_scale", 1.0), "fall_weight": env.get("fall_weight", 0.0),
            "terrain": env.get("terrain"), "action_std": sd["distribution.std_param"].numpy().tolist(), "stop_s": float(env.get("stop_s", 0.0))}
    if cond == "B1":                                           # 참조 동작 표를 같이 둔다(설계 환경의 CPU 시뮬이 같은 참조에 더한다)
        import shutil
        shutil.copyfile(HERE / "zmp_ref.npz", dst / "policy_ref.npz")
        spec["ref"] = "policy_ref.npz"
    np.savez(dst / "policy.npz", **arrs)
    (dst / "policy.json").write_text(json.dumps(spec, ensure_ascii=False, indent=1), encoding="utf-8")
    # 내보낸 계산이 학습 때의 신경망과 같은지
    x = torch.randn(64, arrs["mean"].shape[0])
    h = (x - sd["obs_normalizer._mean"]) / (sd["obs_normalizer._std"] + 1e-2)
    for n, i in enumerate(layers):
        h = torch.nn.functional.linear(h, sd[f"mlp.{i}.weight"], sd[f"mlp.{i}.bias"])
        if n < len(layers) - 1:
            h = torch.nn.functional.elu(h)
    from sim.walk.policy_net import Policy
    y = Policy(dst).act(x.numpy())
    assert np.abs(y - h.numpy()).max() < 1e-4, "내보낸 정책이 학습 신경망과 다르다"
    print(f"[export] {run.name} {ck.name} → {dst.name}/policy.npz·policy.json (관측 {arrs['mean'].shape[0]}, 행동 {arrs['b' + str(len(layers) - 1)].shape[0]})")
    return dst / "policy.npz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    export(Path(a.run), a.ckpt, a.out)


if __name__ == "__main__":
    main()
