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
    max_speed: float = 0.15       # [m/s] 말단 최대 속도
    max_joint_speed: float = 1.0  # [rad/s]
    max_joint_lead: float = 0.5   # [rad] 관절 명령이 측정 자세보다 앞설 수 있는 최대 폭 (팔이 늦으면 명령이 기다림, 브리지 속도 검사 0.72 rad 아래)
    timeout_s: float = 0.2        # 팀 규칙: 0.2초 동안 메시지가 없으면 인식부 고장
    home_xyz: Tuple[float, float, float] = (0.16, 0.0, 0.10)
    gripper_lock_s: float = 0.6   # 그리퍼가 물리적으로 움직이는 시간. 답답하면 줄인다
    require_joint_state: bool = True  # True: 로봇 현재 자세를 알기 전에는 움직이지 않음
    arm: ArmModel = field(default_factory=ArmModel)
    # 가장자리 이동(조이스틱식): 화면을 좌우 절반으로 나눠 조작 손은 활성화한 쪽 절반을 쓴다. 손이 그 절반의
    # 가장자리 띠(바깥 화면 끝·가운데 경계선·위·아래) 안에 들어가면 들어간 깊이에 비례해 기준점을 그 방향으로
    # 계속 민다(최고 edge_speed). 공간 끝에 닿아 더 갈 곳이 없을 때 계속 움직이게 한다.
    edge_band: float = 0.10       # 띠 폭 [영상 너비 비율]
    edge_speed: float = 0.15      # [m/s] 띠 끝에서의 속도(= max_speed, 그 이상은 max_speed 에 막힘). 0 이면 끔
    frame_h: float = 0.75         # 영상 높이 / 너비 (x, y 모두 너비로 정규화, 640x480)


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
        self.half = (0.0, 1.0)    # 조작 손이 쓰는 화면 절반 (영상 x 범위, 활성화 때 정함)
        self.synced = False       # 목표를 실제 자세에 맞춘 뒤 IDLE/TIMEOUT 전까지 유지 (HOLD 뒤엔 다시 맞추지 않음)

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
            self.synced = False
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
            if hand.mode == MODE_IDLE:
                self.synced = False
            return self._out(True, 'IDLE' if hand.mode == MODE_IDLE else 'HOLD')

        fresh = not self.engaged
        if fresh and ee_xyz is not None and not self.synced:
            # 활성화 때만 실제 자세로 재동기화. HOLD(그리퍼 전환 등) 뒤에도 맞추면 실물 팔 처짐만큼 목표가 매번 내려간다
            self._init_pose(ee_xyz, joints_meas)
            self.synced = True
        if fresh:
            self.half = (0.0, 0.5) if hand.x < 0.5 else (0.5, 1.0)  # 활성화한 쪽 절반이 조작 공간
        if fresh or hand.mode != self.cur_mode or self.relatch:
            self.hand_ref = (hand.x, hand.y)           # (손 x,y, 로봇 위치)를 새 기준점으로 -> 점프 방지
            self.robot_ref = self.target
            self.engaged = True
            self.cur_mode = hand.mode
            self.relatch = False

        if now < self.lock_until:
            self.relatch = True
            return self._out(False, 'GRIPPER_LOCK')

        self._edge_drive(hand, dt)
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
        if joints_meas is not None and p.max_joint_lead > 0:
            self.joints = _move_towards(joints_meas, self.joints, p.max_joint_lead)
        return self._out(False, 'TRACKING')

    # ------------------------------------------------------------------
    def _init_pose(self, ee_xyz, joints_meas):
        self.target = tuple(float(v) for v in ee_xyz)
        if joints_meas is not None:
            self.joints = [float(v) for v in joints_meas]
        else:
            self.joints = ik(self.target, self.p.arm).joints

    def _to_robot(self, dx: float, dy: float, mode: int, gain_xy: float, gain_z: float):
        """영상 좌표 변화(dx 오른쪽+, dy 아래+, 반전 전) -> 로봇 베이스 좌표 변화"""
        p = self.p
        if p.mirror_x:
            dx = -dx                                   # 사용자 오른쪽 = 영상 왼쪽
        dup = -dy                                      # 영상 y 는 아래가 +
        if mode == MODE_HEIGHT:
            cam = (0.0, 0.0, gain_z * dup)            # HEIGHT: y 변화량만, x 는 무시
        else:
            cam = (gain_xy * dx, gain_xy * dup, 0.0)
        r = p.rotation
        return [r[0] * cam[0] + r[1] * cam[1] + r[2] * cam[2],
                r[3] * cam[0] + r[4] * cam[1] + r[5] * cam[2],
                r[6] * cam[0] + r[7] * cam[1] + r[8] * cam[2]]

    def _offset(self, hand: HandInput):
        p = self.p
        return self._to_robot(hand.x - self.hand_ref[0], hand.y - self.hand_ref[1], hand.mode,
                              p.gain_xy, p.gain_z)

    def _edge_drive(self, hand: HandInput, dt: float):
        """가장자리 띠 안의 깊이(0~1)만큼 기준점을 edge_speed 로 민다. 목표가 작업 공간 끝에 닿으면 그 축은 멈춘다
        (그래야 손을 안쪽으로 되돌리는 즉시 로봇도 되돌아온다)."""
        p = self.p
        if p.edge_speed <= 0 or p.edge_band <= 0:
            return

        def depth(v, hi):  # 낮은 쪽 띠면 음수, 높은 쪽 띠면 양수, 띠 밖이면 0
            return (max(0.0, v - (hi - p.edge_band)) - max(0.0, p.edge_band - v)) / p.edge_band

        lo, hi = self.half
        ex = max(-1.0, min(1.0, depth(hand.x - lo, hi - lo)))  # 절반 안 좌표로: 가운데 경계선도 가장자리
        ey = max(-1.0, min(1.0, depth(hand.y, p.frame_h)))
        if ex == 0.0 and ey == 0.0:
            return
        vel = self._to_robot(ex, ey, hand.mode, p.edge_speed, p.edge_speed)
        off = self._offset(hand)
        ref = list(self.robot_ref)
        for i, v in enumerate(vel):
            if (v > 0 and ref[i] + off[i] < p.ws_max[i]) or (v < 0 and ref[i] + off[i] > p.ws_min[i]):
                ref[i] += v * dt
        self.robot_ref = tuple(ref)

    def _goal(self, hand: HandInput):
        p = self.p
        d = self._offset(hand)
        return tuple(max(lo, min(hi, ref + dd))
                     for ref, dd, lo, hi in zip(self.robot_ref, d, p.ws_min, p.ws_max))

    def _out(self, hold: bool, state: str) -> Command:
        self.state = state
        tgt = self.target if self.target is not None else (0.0, 0.0, 0.0)
        return Command(hold, state, tgt, list(self.joints) if self.joints else [],
                       self.gripper, self.clamped)
