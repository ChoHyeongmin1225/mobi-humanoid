# 프로젝트 셸 준비 — 사용법: source env.sh
# - 랩실 PC 셸의 ROS 경로(PYTHONPATH, LD_LIBRARY_PATH)가 .venv 파이썬에 섞이지 않게 이 셸에서만 비운다.
# - 프로젝트 .venv(uv, Python 3.12)를 켜고, MuJoCo 오프스크린 렌더(EGL)를 기본으로 둔다(창을 띄우지 않음).
_ph_root="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
unset PYTHONPATH LD_LIBRARY_PATH
# shellcheck disable=SC1091
source "$_ph_root/.venv/bin/activate"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
unset _ph_root
