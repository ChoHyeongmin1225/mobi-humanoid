"""W2 학습 묶음: 실행 목록을 차례로 돌린다(실행마다 따로 프로세스 — GPU 메모리를 끝날 때마다 돌려준다). 끝난 실행은 건너뛴다.

    .venv-rl/bin/python -m sim.walk.rl.batch main --seeds 1 2 3 4 5 [--iters 2000]

묶음(JOBS): main = 조건 B2~B5 × 발(flat·rocker), b1 = ToddlerBot식, h5 = 고관절 롤 한계 0.6·0.8배(B3 평발), h3 = 낙하 보상 ±(B4 굴림 발),
face = 얼굴 각속도 벌점을 키운 B5 굴림 발·B3 평발, armc = 팔을 다리에 묶는 보상으로 배운 B5 굴림 발, w3 = 공동 설계(서보 구성 × 발 × 발 간격, 조건 B5).
씨앗이 바깥 고리다(씨앗 1을 모든 조건에 먼저). 실행마다 끝나면 정책을 내보낸다(export). 공용 PC라 실행을 시작하기 전에 다른 사용자의
GPU 계산 프로세스를 본다 — 있으면 기다린다(최대 wait_min분, 그 뒤에는 적고 진행).
"""
from __future__ import annotations

import argparse
import os
import pwd
import subprocess
import sys
import time
from pathlib import Path

from sim.walk.rl.robot import ROOT

OUT = Path(os.environ.get("WALK_OUT") or ROOT / "out" / "rl")     # 얼려 둔 코드 사본에서 돌릴 때 결과는 저장소의 out/rl로(환경 변수 WALK_OUT)
JOBS = {
    # 본 묶음: 조건 B2~B5 × 발 둘. 순서는 탈이 나기 쉬운 것부터(걸음을 늦게 찾는 B3 평발, 모양 보상이 많은 B5 굴림 발) — 씨앗 1의 결과를 빨리 본다
    "main": [("B3", "flat", {}), ("B5", "rocker", {}), ("B4", "rocker", {}), ("B2", "flat", {}), ("B3", "rocker", {}), ("B5", "flat", {}), ("B2", "rocker", {}),
             ("B4", "flat", {})],
    # 같은 본 묶음인데 첫 둘의 순서만 바꾼 것 — 두 프로세스를 main과 main_r로 돌리면 첫 쌍에서 B3 평발과 B5 굴림 발을 같이 본다
    "main_r": [("B5", "rocker", {}), ("B3", "flat", {}), ("B4", "rocker", {}), ("B2", "flat", {}), ("B3", "rocker", {}), ("B5", "flat", {}), ("B2", "rocker", {}),
               ("B4", "flat", {})],
    "b1": [("B1", "flat", {})],
    "h5": [("B3", "flat", {"hip_roll_scale": 0.6, "tag": "h5x06"}), ("B3", "flat", {"hip_roll_scale": 0.8, "tag": "h5x08"})],
    "h3": [("B4", "rocker", {"fall_weight": 1.0, "tag": "h3p1"}), ("B4", "rocker", {"fall_weight": -1.0, "tag": "h3m1"})],
    # 얼굴 각속도 벌점을 다섯 배(0.2 → 1.0)로 키운 변형: 굴림 발 B5(뒤뚱이 주는가)와 평발 B3(걸음이 얼마나 웅크려지는가)
    "face": [("B5", "rocker", {"tag": "facew1", "walk_set": "rl.reward.phone_w=1.0"}), ("B3", "flat", {"tag": "facew1", "walk_set": "rl.reward.phone_w=1.0"})],
    "face_r": [("B5", "rocker", {"tag": "facew1", "walk_set": "rl.reward.phone_w=1.0"})],     # face의 굴림 발 쪽만(먼저 돌려 보려고)
    "face_f": [("B3", "flat", {"tag": "facew1", "walk_set": "rl.reward.phone_w=1.0"})],       # face의 평발 쪽만
    # 팔을 같은 쪽 다리에 묶는 보상(arm_mode couple)으로 배운 B5 굴림 발 — 기본(세로 각운동량 줄이기)은 B4·B5에서 팔이 다리보다 활보의 8~27% 늦었다(101번)
    "armc": [("B5", "rocker", {"tag": "armc", "walk_set": "rl.reward.arm_mode=couple"})],
    # W3 공동 설계(문서 H4): 서보 3조합(R3 지금 · W1 고관절 피치 W150 · W2 + 무릎 W150) × 발 3종 × 발 간격 2 — 본 묶음에 있는 둘(R3 평발·굴림 발)은 뺀다
    "w3": [("B5", f"{k}{sp}", {"option": o}) for o in ("R3", "W1", "W2") for sp in ("", "66") for k in ("flat", "rocker", "toe")
           if not (o == "R3" and sp == "" and k in ("flat", "rocker"))],
    # 관문 G1 뒤(2026-11-17, 사용자 결정: 굴림 발·R3·83 mm): 실제 발판에 맞춘 굴림 발바닥 후보(params rl.soles — 뒤꿈치 호 반지름 36·27 mm)로 조건 B5를 다시 배운다
    "sole": [("B5", "solea", {}), ("B5", "soleb", {})],
    # 사용자 결정 5-2 가(2026-11-17: 중심 주장 = 포획 구조 보상 + 발바닥 굴림)의 뒷받침 — B4가 B3에 더한 두 보상 묶음을 하나씩만 켠다(가중치 0 = 그 항을 끈다).
    # capt = 포획 구조만(발 자리 · 궤도 에너지), lat = 옆 방향만(옆 흔들림 · 걸음 폭 · 고관절 롤 토크). B3(둘 다 끔)·B4(둘 다 켬)의 굴림 발 실행과 견준다
    "b4split": [("B4", "rocker", {"tag": "capt", "walk_set": "rl.reward.sway=0.0,rl.reward.step_width=0.0,rl.reward.hip_roll_torque=0.0"}),
                ("B4", "rocker", {"tag": "lat", "walk_set": "rl.reward.capture_placement=0.0,rl.reward.orbital_energy=0.0"})],
    # 마지막 정책(4단계 보행 — 사용자 결정 5-1 가, 2026-11-17): 설계 발판(발 종류 plate = params/robot.yaml foot_parts.rocker)에서 조건 B5.
    # final_turn = 돌기 추종을 키운 조건(5-3 나: 180° 목표 4초), final_heat = 서보 발열 벌점(5-1 가에 붙인 권고 — 가중치 둘). 무릎 목표 여유는 넣지 않는다(5-5 나)
    # 5-2 실험의 둘째(사용자 결정 5-2 가): 설계 발판에서 한 가지씩만 바꾼 발바닥(params/walk.yaml rl.soles soled~soleh) — 앞꿈치 호 반지름 40·80, 뒤꿈치 호 반지름 20,
    # 발 앞쪽 10 mm 짧게·길게. 설계 발판 그대로(final)·뒤꿈치 호 36(sole의 solea)·평발(W3)과 견준다
    "solevar": [("B5", "soled", {}), ("B5", "solee", {}), ("B5", "solef", {}), ("B5", "soleg", {}), ("B5", "soleh", {})],
    "final": [("B5", "plate", {})],
    # 단계 4-1: 자기 충돌 감시의 여유(5 mm)를 지키는 걸음 — 다리 형상에 여유를 주고 그 안으로 다가오면 벌점
    "clear": [("B5", "plate", {"tag": "clear8", "walk_set": "rl.leg_margin_mm=8.0"}), ("B5", "plate", {"tag": "clear10", "walk_set": "rl.leg_margin_mm=10.0"})],
    "clear10": [("B5", "plate", {"tag": "clear10", "walk_set": "rl.leg_margin_mm=10.0"})],
    # 단계 4-1: 실물에 올릴 조건 — 다리 사이 여유 10 mm(자기 충돌 감시) + 포획점 칸의 일정한 치우침 x ±15 · y ±10 mm(추정기의 치우침)
    "real": [("B5", "plate", {"tag": "real", "walk_set": "rl.leg_margin_mm=10.0,randomize.capture_bias_mm.x=15.0,randomize.capture_bias_mm.y=10.0"})],
    # real + 멈춤 걸음(서기 명령 뒤 1.2초 = 두 걸음을 더 디뎌 발을 모으고, 서 있을 때 서기 자세·발 엇갈림 벌점, 서기 명령 비율 15%)
    "real2": [("B5", "plate", {"tag": "real2", "walk_set": "rl.leg_margin_mm=10.0,randomize.capture_bias_mm.x=15.0,randomize.capture_bias_mm.y=10.0,"
                                                           "rl.stop_s=1.2,rl.reward.stand_pose=-5.0,rl.reward.stand_stagger=-10.0,rl.command.standing=0.15"})],
    "final_turn": [("B5", "plate", {"tag": "turn", "walk_set": "rl.reward.track_yaw=2.0,rl.reward.yaw_std=0.25"})],
    "final_heat": [("B5", "plate", {"tag": "heat2", "walk_set": "rl.reward.servo_heat=-2.0"}), ("B5", "plate", {"tag": "heat5", "walk_set": "rl.reward.servo_heat=-5.0"})],
}


def others_on_gpu(min_mb: int = 4000) -> list:
    """다른 사용자의 GPU 계산 프로세스 [(pid, 사용자, MiB)] — min_mb 넘게 쓰는 것만."""
    try:
        txt = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=20).stdout
    except Exception:
        return []
    me = os.getuid()
    out = []
    for line in txt.strip().splitlines():
        try:
            pid, mb = (int(x) for x in line.split(","))
            uid = os.stat(f"/proc/{pid}").st_uid
        except (ValueError, OSError):
            continue
        if uid != me and mb >= min_mb:
            out.append((pid, pwd.getpwuid(uid).pw_name, mb))
    return out


def run_name(cond, foot, option, seed, tag=None) -> str:
    return f"{cond}_{foot}_{option}_s{seed}" + (f"_{tag}" if tag else "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sets", nargs="+", choices=sorted(JOBS))
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    ap.add_argument("--iters", type=int, default=2000)
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--option", default="R3")
    ap.add_argument("--wait-min", type=int, default=120)
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--share", action="store_true")          # 여러 줄기가 같은 묶음을 나눠 돌린다: 실행마다 <이름>.claim을 먼저 만든 줄기만 그 실행을 돌린다
    a = ap.parse_args()
    jobs = [(c, f, kw, s) for s in a.seeds for name in a.sets for c, f, kw in JOBS[name]]
    log = OUT / "batch.log"
    OUT.mkdir(parents=True, exist_ok=True)

    def say(msg):
        line = f"{time.strftime('%m-%d %H:%M:%S')} {msg}"
        print(line, flush=True)
        with open(log, "a", encoding="utf-8") as f:
            f.write(line + "\n")
    say(f"묶음 {a.sets} 씨앗 {a.seeds} 반복 {a.iters} — 실행 {len(jobs)}개")
    for k, (cond, foot, kw, seed) in enumerate(jobs):
        option = kw.get("option", a.option)
        name = run_name(cond, foot, option, seed, kw.get("tag"))
        d = OUT / name
        if (d / f"model_{a.iters - 1}.pt").exists() and (d / "policy.npz").exists():
            say(f"[{k + 1}/{len(jobs)}] {name}: 이미 끝남")
            continue
        if a.dry:
            say(f"[{k + 1}/{len(jobs)}] {name}: (시험) 돌릴 것")
            continue
        claim = OUT / f"{name}.claim"
        if a.share:
            try:
                os.close(os.open(claim, os.O_CREAT | os.O_EXCL | os.O_WRONLY))
            except FileExistsError:
                say(f"[{k + 1}/{len(jobs)}] {name}: 다른 줄기가 돌리는 중")
                continue
        t_wait = time.time()
        while True:
            oth = others_on_gpu()
            if not oth or time.time() - t_wait > a.wait_min * 60:
                break
            say(f"다른 사용자의 GPU 작업이 있어 기다림: {oth}")
            time.sleep(120)
        if oth:
            say(f"기다린 지 {a.wait_min}분 — 다른 사용자의 GPU 작업이 남아 있지만 진행: {oth}")
        cmd = [sys.executable, "-m", "sim.walk.rl.train", "--cond", cond, "--foot", foot, "--option", option, "--seed", str(seed), "--iters", str(a.iters),
               "--envs", str(a.envs)]
        for key, flag in (("tag", "--tag"), ("hip_roll_scale", "--hip-roll-scale"), ("fall_weight", "--fall-weight")):
            if key in kw:
                cmd += [flag, str(kw[key])]
        t0 = time.time()
        mod = os.pathsep.join(str(ROOT / d) for d in ("hardware", "software")) + os.pathsep + str(ROOT)     # 코드는 hardware/·software/에 있다(2026-12-02)
        env = dict(os.environ, PYTHONPATH=mod)
        env.pop("WALK_SET", None)                            # 본 실행은 파일 값 그대로 — 변형만 값 바꾸기를 건다
        if kw.get("walk_set"):
            env["WALK_SET"] = kw["walk_set"]
        try:
            with open(OUT / f"{name}.log", "w", encoding="utf-8") as f:
                rc = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, env=env).returncode
            if rc != 0 or not (d / f"model_{a.iters - 1}.pt").exists():
                say(f"[{k + 1}/{len(jobs)}] {name}: 실패(코드 {rc}) — {OUT / (name + '.log')}")
                continue
            rc2 = subprocess.run([sys.executable, "-m", "sim.walk.rl.export", str(d)], cwd=ROOT, capture_output=True, text=True,
                                 env=dict(os.environ, PYTHONPATH=mod))
            say(f"[{k + 1}/{len(jobs)}] {name}: 끝 {time.time() - t0:.0f}s" + ("" if rc2.returncode == 0 else f" — 내보내기 실패: {rc2.stderr[-300:]}"))
        finally:
            if a.share:
                claim.unlink(missing_ok=True)                # 끝났거나 실패했으면 표시를 지운다(실패한 실행은 다음 줄기가 다시 돌릴 수 있다)
    say("묶음 끝")


if __name__ == "__main__":
    main()
