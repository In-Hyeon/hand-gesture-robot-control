"""손 상태(/hand/state) -> 로봇 명령 변환 핵심 로직. ROS 비의존 순수 파이썬(단위 테스트 가능).

팀 규칙(hand_teleop_msgs/README.md, v0.1.2)을 그대로 따른다.
- 인식부가 클러치 상태 기계를 소유한다. 이 노드는 `mode`만 본다 (confidence 는 쓰지 않는다).
- mode 가 IDLE/HOLD 에서 MOVE/HEIGHT 로 들어갈 때, 그리고 MOVE <-> HEIGHT 로 바뀔 때마다
  (손 x,y 와 현재 로봇 위치)를 새 기준점으로 잡는다 (클러치 기준 상대 매핑).
- /hand/state 가 timeout_s(0.2초) 동안 안 오면 인식부 고장으로 보고 일시정지. 다시 오면 기준점을 새로 잡는다.
- IDLE/HOLD 에서도 hold=true 로 계속 명령을 낸다(호출하는 노드가 30Hz 로 발행).
- 그리퍼는 메시지의 목표 상태를 모드와 상관없이 따른다. 전환 직후 gripper_lock_s 동안은 위치 고정.

상태 문자열: WAIT_JOINT_STATE / TIMEOUT / IDLE / HOLD / GRIPPER_LOCK / TRACKING
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from .kinematics import ArmModel, ik

# hand_teleop_msgs/msg/HandState 의 상수와 같아야 한다 (command_node 가 시작할 때 검사한다)
MODE_IDLE = 0
MODE_MOVE = 1
MODE_HEIGHT = 2
MODE_HOLD = 3
GRIPPER_OPEN = 0
GRIPPER_CLOSE = 1


@dataclass
class GenParams:
    # 사용자 기준 축(오른쪽, 위, 높이모드) -> 로봇 베이스 축(x 앞, y 왼쪽, z 위). row-major 3x3.
    # 기본 가정: 로봇이 사용자와 같은 방향을 보고 놓여 있다 (사용자 오른쪽 = 로봇 -y).
    # 배치가 다르면 부호/축을 바꾼다 (시뮬레이션에서 손을 움직여 확인).
    rotation: Tuple[float, ...] = (0., 1., 0.,
                                   -1., 0., 0.,
                                   0., 0., 1.)
    # /hand/state 의 x 는 좌우 반전하지 않은 카메라 원본 기준이다(사용자의 오른쪽 = 영상 왼쪽 = x 감소).
    # True 면 사용자 시점(오른쪽 +)으로 뒤집어서 쓴다.
    mirror_x: bool = True
    gain_xy: float = 0.5          # [m / 영상 너비(1.0)]. x, y 모두 영상 너비로 정규화되어 있다
    gain_z: float = 0.4
    # 그리퍼 수직 하향 + omx_f URDF 모델 기준으로 영역 전체(24x24x24 격자)가 도달 가능한 값
    ws_min: Tuple[float, float, float] = (0.10, -0.10, 0.02)   # [m] 소프트 작업 공간 (하드 제한은 안전 노드)
    ws_max: Tuple[float, float, float] = (0.20, 0.10, 0.12)
    max_speed: float = 0.10       # [m/s] 말단 최대 속도
    max_joint_speed: float = 1.0  # [rad/s]
    timeout_s: float = 0.2        # 팀 규칙: 0.2초 동안 메시지가 없으면 인식부 고장
    home_xyz: Tuple[float, float, float] = (0.16, 0.0, 0.10)
    gripper_lock_s: float = 0.6   # 그리퍼가 물리적으로 움직이는 시간. 답답하면 줄인다
    require_joint_state: bool = True  # True: 로봇 현재 자세를 알기 전에는 움직이지 않음
    arm: ArmModel = field(default_factory=ArmModel)


@dataclass
class HandInput:
    detected: bool    # HandState.hand_detected
    x: float          # HandState.x (영상 너비로 정규화, 반전 안 함)
    y: float          # HandState.y
    mode: int         # HandState.mode
    gripper: int      # HandState.gripper
    rx_time: float    # 수신 시각 [s] (노드의 시계)


@dataclass
class Command:
    hold: bool
    state: str
    target: Tuple[float, float, float]
    joints: List[float]
    gripper: float
    clamped: bool


def _move_towards(cur: Sequence[float], goal: Sequence[float], max_step: float) -> List[float]:
    return [c + max(-max_step, min(max_step, g - c)) for c, g in zip(cur, goal)]


class CommandGenerator:
    def __init__(self, params: Optional[GenParams] = None):
        self.p = params or GenParams()
        self.reset()

    def reset(self):
        self.target: Optional[Tuple[float, float, float]] = None
        self.joints: Optional[List[float]] = None
        self.gripper = 0.0
        self.engaged = False
        self.cur_mode: Optional[int] = None
        self.hand_ref = (0.0, 0.0)
        self.robot_ref = (0.0, 0.0, 0.0)
        self.lock_until = -1e9
        self.relatch = False
        self.last_t: Optional[float] = None
        self.state = 'WAIT_JOINT_STATE'
        self.clamped = False

    # ------------------------------------------------------------------
    def update(self, hand: Optional[HandInput], now: float,
               ee_xyz: Optional[Sequence[float]] = None,
               joints_meas: Optional[Sequence[float]] = None) -> Command:
        p = self.p
        dt = 0.0 if self.last_t is None else min(max(now - self.last_t, 1e-3), 0.2)
        self.last_t = now

        if self.target is None:
            if ee_xyz is not None:
                self._init_pose(ee_xyz, joints_meas)
            elif not p.require_joint_state:
                self._init_pose(p.home_xyz, None)
            else:
                return self._out(True, 'WAIT_JOINT_STATE')

        # 통신 감시: 메시지가 끊기면 인식부 고장. 복구돼도 MOVE 진입 때 기준점을 새로 잡는다.
        if hand is None or (now - hand.rx_time) > p.timeout_s:
            self.engaged = False
            self.cur_mode = None
            return self._out(True, 'TIMEOUT')

        # 그리퍼: 목표 상태를 모드와 상관없이 따른다 (HOLD 중에도 인식부가 값을 고정해서 보낸다)
        want = 1.0 if hand.gripper == GRIPPER_CLOSE else 0.0
        if want != self.gripper:
            self.gripper = want
            self.lock_until = now + p.gripper_lock_s

        # 위치를 쓸 수 있는 모드는 MOVE/HEIGHT 뿐. hand_detected=false 의 x,y 는 쓰지 않는다.
        if hand.mode not in (MODE_MOVE, MODE_HEIGHT) or not hand.detected:
            self.engaged = False
            self.cur_mode = None
            return self._out(True, 'IDLE' if hand.mode == MODE_IDLE else 'HOLD')

        fresh = not self.engaged
        if fresh and ee_xyz is not None:
            self._init_pose(ee_xyz, joints_meas)      # 조작 시작 시 실제 자세로 재동기화
        if fresh or hand.mode != self.cur_mode or self.relatch:
            self.hand_ref = (hand.x, hand.y)           # (손 x,y, 로봇 위치)를 새 기준점으로 -> 점프 방지
            self.robot_ref = self.target
            self.engaged = True
            self.cur_mode = hand.mode
            self.relatch = False

        if now < self.lock_until:
            self.relatch = True
            return self._out(False, 'GRIPPER_LOCK')

        goal = self._goal(hand)
        step = [g - t for g, t in zip(goal, self.target)]
        n = math.sqrt(sum(s * s for s in step))
        max_step = p.max_speed * dt
        if n > max_step:
            k = (max_step / n) if n > 0 else 0.0
            step = [s * k for s in step]
        cand = tuple(t + s for t, s in zip(self.target, step))

        res = ik(cand, p.arm)
        self.target = res.reached
        self.clamped = res.clamped
        self.joints = _move_towards(self.joints, res.joints, p.max_joint_speed * dt)
        return self._out(False, 'TRACKING')

    # ------------------------------------------------------------------
    def _init_pose(self, ee_xyz, joints_meas):
        self.target = tuple(float(v) for v in ee_xyz)
        if joints_meas is not None:
            self.joints = [float(v) for v in joints_meas]
        else:
            self.joints = ik(self.target, self.p.arm).joints

    def _goal(self, hand: HandInput):
        p = self.p
        dx = hand.x - self.hand_ref[0]
        if p.mirror_x:
            dx = -dx                                   # 사용자 오른쪽 = 영상 왼쪽
        dup = -(hand.y - self.hand_ref[1])            # 영상 y 는 아래가 +
        if hand.mode == MODE_HEIGHT:
            cam = (0.0, 0.0, p.gain_z * dup)          # HEIGHT: y 변화량만, x 는 무시
        else:
            cam = (p.gain_xy * dx, p.gain_xy * dup, 0.0)
        r = p.rotation
        d = [r[0] * cam[0] + r[1] * cam[1] + r[2] * cam[2],
             r[3] * cam[0] + r[4] * cam[1] + r[5] * cam[2],
             r[6] * cam[0] + r[7] * cam[1] + r[8] * cam[2]]
        return tuple(max(lo, min(hi, ref + dd))
                     for ref, dd, lo, hi in zip(self.robot_ref, d, p.ws_min, p.ws_max))

    def _out(self, hold: bool, state: str) -> Command:
        self.state = state
        tgt = self.target if self.target is not None else (0.0, 0.0, 0.0)
        return Command(hold, state, tgt, list(self.joints) if self.joints else [],
                       self.gripper, self.clamped)
