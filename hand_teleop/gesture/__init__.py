"""제스처 판별 (양손 방식): 명령 손 제스처 → mode·gripper, 활성화·정지. ROS 없음.

- team_bridge.py: 노드가 부르는 곳 (TwoHandGestures)
- rules.py / features.py: 규칙 기반 판별 (손가락 관절 각도, 임계값은 웹캠 실측으로 맞춤)
"""
