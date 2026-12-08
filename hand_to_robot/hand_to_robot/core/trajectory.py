"""RobotCmd -> JointTrajectory 의 위치 목록 만들기 (ROS 비의존 순수 파이썬, 단위 테스트 가능).

로봇 구성에 따라 그리퍼가 다르다 (OMX_FINDINGS.md 참고)
  omx_f             : 팔 5관절 궤적 + 별도 gripper_controller(액션)      -> use_gripper_joint=False
  omx_f_follower_ai : arm_controller 하나에 6관절(gripper_joint_1 포함)  -> use_gripper_joint=True  (OMX-AI)

OMX-AI 처럼 그리퍼가 궤적에 포함되면, 그리퍼를 바꾸는 동안(인식부 HOLD 구간)에도 궤적이 나가야 한다.
그래서 hold=true 라도 그리퍼 목표가 바뀌었으면 마지막 팔 자세 + 새 그리퍼 값으로 보낸다.
"""
from typing import List, Optional, Sequence


class TrajectoryBuilder:
    def __init__(self, n_arm: int = 5, use_gripper_joint: bool = True,
                 gripper_open: float = 0.0, gripper_close: float = 0.0):
        self.n_arm = n_arm
        self.use_gripper_joint = use_gripper_joint
        self.gripper_open = gripper_open
        self.gripper_close = gripper_close
        self.last_joints: Optional[List[float]] = None
        self.last_gripper_cmd: Optional[float] = None

    @property
    def gripper_configured(self) -> bool:
        """열림/닫힘 값이 서로 다를 때만 그리퍼가 실제로 움직인다 (같으면 미설정으로 본다)"""
        return self.gripper_open != self.gripper_close

    def gripper_value(self, cmd: float) -> float:
        return self.gripper_open + (self.gripper_close - self.gripper_open) * float(cmd)

    def build(self, hold: bool, joints: Sequence[float], gripper_cmd: float) -> Optional[List[float]]:
        """보낼 위치 목록(팔 n_arm개 [+ 그리퍼 1개]) 또는 None(보내지 않음)"""
        have_joints = len(joints) == self.n_arm
        changed = (self.last_gripper_cmd is not None and gripper_cmd != self.last_gripper_cmd)
        if self.last_gripper_cmd is None:
            self.last_gripper_cmd = gripper_cmd            # 시작 시점의 값은 현재 상태로 간주 (보내지 않음)

        if not hold and have_joints:
            arm = [float(v) for v in joints]
            self.last_joints = arm
        elif hold and self.use_gripper_joint and changed and (have_joints or self.last_joints):
            arm = [float(v) for v in joints] if have_joints else list(self.last_joints)
            self.last_joints = arm
        else:
            return None

        self.last_gripper_cmd = gripper_cmd
        if self.use_gripper_joint:
            return arm + [self.gripper_value(gripper_cmd)]
        return arm
