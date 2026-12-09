#!/usr/bin/env bash
# 인식 노드 + 미리보기 창 실행. 파일 관리자에서 더블클릭(또는 우클릭 → 프로그램으로 실행)하거나 터미널에서:
#   ./run_preview.sh                       # 기본 (필터 stateaware, 제스처 켬)
#   ./run_preview.sh -p filter:=none       # ROS 파라미터 추가
# 종료: 이 터미널에서 Ctrl+C (종료 때 속도별 손 놓침 표가 나온다)
cd "$(dirname "$(readlink -f "$0")")" || exit 1
pause=0
if [ "$1" = "--pause" ]; then pause=1; shift; fi  # 바탕화면 아이콘용: 끝난 뒤 터미널을 바로 닫지 않음
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p preview:=true "$@"
if [ "$pause" = 1 ]; then read -rp "끝났습니다. Enter를 누르면 창이 닫힙니다."; fi
