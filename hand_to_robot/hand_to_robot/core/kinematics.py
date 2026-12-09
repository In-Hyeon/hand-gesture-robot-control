"""OMX-F 계열 5자유도 팔용 위치 전용(position-only) 해석 IK/FK. ROS 비의존 순수 파이썬.

구조 가정
  joint1: 베이스 yaw
  joint2,3,4: 같은 수직면 안의 pitch 관절 (어깨, 팔꿈치, 손목)
  joint5: 손목 roll (여기서는 0 고정)
  말단(그리퍼) 기울기는 tool_pitch 로 고정하고 위치만 맞춘다.

기본값은 open_manipulator_description 의 omx_f URDF(omx_f_arm.urdf.xacro, omx_f.urdf.xacro)에서 가져왔다.
  joint1 (z축) 위치  (-0.01125, 0, 0.034)      -> base_x, 높이의 일부
  joint2 (y축)       joint1 위 0.0635           -> base_height = 0.034 + 0.0635 = 0.0975
  joint3 (y축)       joint2 기준 (0.0415, 0, 0.11315) -> l2 = 길이, zero_angle = 영점에서의 기울기(수평 위 69.9도)
  joint4 (y축)       joint3 기준 (0.162, 0, 0)  -> l3
  joint5 (x축)       joint4 기준 (0.0287, 0, 0), end_effector (0.09193, -0.0016, 0) -> tool = 0.12063
  y축 양(+)의 회전은 링크를 앞/아래로 숙인다: 링크 방향각 = 영점각 - (누적 관절각).
  sign/offset 은 이 관계로 정했다 (로봇 관절값 = sign * 수학각 + offset).
  말단의 y방향 1.6mm 오프셋은 무시한다. 관절 한계는 서보 위치 한계(틱)에서 추정한 값이다.
  !! 실제 로봇/Gazebo 의 /joint_states 와 대조해 확인하기 전까지는 "URDF 기준" 값이다 !!
"""
import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

# URDF 값 (omx_f)
_J3_X, _J3_Z = 0.0415, 0.11315            # joint3 의 joint2 기준 위치
_ZERO_ANGLE = math.atan2(_J3_Z, _J3_X)    # 영점에서 shoulder->elbow 링크의 수평 대비 기울기 (약 69.9도)


@dataclass
class ArmModel:
    base_x: float = -0.01125     # [m] joint1(yaw) 축의 x 위치 (베이스 프레임 link0 기준)
    base_height: float = 0.0975  # [m] 베이스 ~ joint2(어깨) 축 높이
    l2: float = math.hypot(_J3_X, _J3_Z)   # [m] 어깨 ~ 팔꿈치 (0.12052)
    l3: float = 0.162            # [m] 팔꿈치 ~ 손목
    tool: float = 0.0287 + 0.09193         # [m] 손목 ~ end_effector_link (0.12063)
    tool_pitch: float = -math.pi / 2       # [rad] 말단 기울기. 팀 규칙: 그리퍼 수직 하향 고정 (수평 0, 위 +)
    sign: Tuple[float, float, float] = (-1.0, -1.0, -1.0)                    # joint2..4
    offset: Tuple[float, float, float] = (_ZERO_ANGLE, -_ZERO_ANGLE, 0.0)    # joint2..4 [rad]
    limits: Tuple[Tuple[float, float], ...] = (                               # 서보 한계에서 추정
        (-3.14, 3.14), (-1.868, 1.658), (-1.571, 1.675), (-3.14, 3.14), (-3.14, 3.14))


@dataclass
class IKResult:
    joints: List[float]                 # joint1..joint5 [rad]
    reached: Tuple[float, float, float]  # 실제 도달하는 말단 위치 (FK 결과)
    clamped: bool                        # 도달 범위/관절 한계 때문에 보정되었는가


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def fk(joints: Sequence[float], m: ArmModel) -> Tuple[float, float, float]:
    th1 = joints[0]
    t2, t3, t4 = [(joints[i + 1] - m.offset[i]) / m.sign[i] for i in range(3)]
    a1 = t2
    a2 = t2 + t3
    a3 = a2 + t4
    r = m.l2 * math.cos(a1) + m.l3 * math.cos(a2) + m.tool * math.cos(a3)
    z = m.base_height + m.l2 * math.sin(a1) + m.l3 * math.sin(a2) + m.tool * math.sin(a3)
    return (m.base_x + r * math.cos(th1), r * math.sin(th1), z)


def ik(xyz: Sequence[float], m: ArmModel) -> IKResult:
    x, y, z = xyz
    clamped = False
    x = x - m.base_x                      # joint1 축 기준으로 변환
    r = math.hypot(x, y)
    th1 = math.atan2(y, x) if r > 1e-6 else 0.0

    # 손목 점 (수직면 좌표)
    xw = r - m.tool * math.cos(m.tool_pitch)
    zw = z - m.base_height - m.tool * math.sin(m.tool_pitch)
    d = math.hypot(xw, zw)
    dmax = m.l2 + m.l3 - 1e-3
    dmin = abs(m.l2 - m.l3) + 1e-3
    if d > dmax or d < dmin:
        clamped = True
        if d < 1e-9:
            xw, zw, d = dmin, 0.0, dmin
        else:
            s = _clamp(d, dmin, dmax) / d
            xw, zw, d = xw * s, zw * s, d * s

    c = _clamp((d * d - m.l2 ** 2 - m.l3 ** 2) / (2 * m.l2 * m.l3), -1.0, 1.0)
    t3 = -math.acos(c)  # elbow-up
    t2 = math.atan2(zw, xw) - math.atan2(m.l3 * math.sin(t3), m.l2 + m.l3 * math.cos(t3))
    t4 = m.tool_pitch - (t2 + t3)

    raw = [th1,
           m.sign[0] * t2 + m.offset[0],
           m.sign[1] * t3 + m.offset[1],
           m.sign[2] * t4 + m.offset[2],
           0.0]
    joints = []
    for v, (lo, hi) in zip(raw, m.limits):
        cv = _clamp(v, lo, hi)
        if cv != v:
            clamped = True
        joints.append(cv)
    return IKResult(joints, fk(joints, m), clamped)
