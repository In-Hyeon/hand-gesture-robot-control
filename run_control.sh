#!/usr/bin/env bash
# 실물 OMX-AI 통합 조작 창: 포트 연결 → 준비 자세 → 조종 노드 → 미리보기 + 정지·정지 해제 (hand_teleop/control_app.py)
#   ./run_control.sh                 # 기본 카메라 0
#   ./run_control.sh -p cam:=4       # 외장 웹캠 등 ROS 파라미터 추가 (인식 노드에 전달)
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
exec .venv-ros/bin/python -m hand_teleop.control_app --ros-args -p preview:=true -p mode_when_tracking:=move "$@"
