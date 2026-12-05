"""OMX-F 계열 5자유도 팔용 위치 전용(position-only) 해석 IK/FK. ROS 비의존 순수 파이썬.

구조 가정
  joint1: 베이스 yaw
  joint2,3,4: 같은 수직면 안의 pitch 관절 (어깨, 팔꿈치, 손목)
  joint5: 손목 roll (여기서는 0 고정)
  말단(그리퍼) 기울기는 tool_pitch 로 고정하고 위치만 맞춘다.

!! 아래 기본 링크 길이, 부호(sign), 오프셋(offset), 관절 한계는 임시값이다 !!
   실제 URDF(open_manipulator_description)와 비교해 반드시 교체/보정해야 한다.
   (sign/offset: 로봇 관절값 = sign * 수학각 + offset)
"""
import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple


@dataclass
class ArmModel:
    base_height: float = 0.077   # [m] 베이스 회전축 ~ 어깨 축 높이 (임시)
    l2: float = 0.130            # [m] 어깨 ~ 팔꿈치 (임시)
    l3: float = 0.124            # [m] 팔꿈치 ~ 손목 (임시)
    tool: float = 0.126          # [m] 손목 ~ 그리퍼 끝 (임시)
    tool_pitch: float = 0.0      # [rad] 말단 기울기 (수평 0, 위쪽 +)
    sign: Tuple[float, float, float] = (1.0, 1.0, 1.0)      # joint2..4
    offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)    # joint2..4 [rad]
    limits: Tuple[Tuple[float, float], ...] = (
        (-3.14, 3.14), (-3.14, 3.14), (-3.14, 3.14), (-3.14, 3.14), (-3.14, 3.14))  # 임시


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
    return (r * math.cos(th1), r * math.sin(th1), z)


def ik(xyz: Sequence[float], m: ArmModel) -> IKResult:
    x, y, z = xyz
    clamped = False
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
