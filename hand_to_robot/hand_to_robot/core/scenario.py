"""장비 없이 노드를 시험하기 위한 가짜 /hand/state 시나리오 (24초 주기, 순수 함수).
인식부의 실제 동작 규칙(HandState v0.1.2)을 흉내 낸다: 활성화 직후 한 프레임 HOLD, 그리퍼 전환 중 HOLD,
짧은 끊김 유예(hand_detected=false + HOLD), 정지 후보(HOLD) 후 IDLE, 인식부 고장(메시지 없음).
반환: None(메시지 없음) 또는 (detected, x, y, mode, gripper)
"""
import math
from .generator import MODE_HEIGHT, MODE_HOLD, MODE_IDLE, MODE_MOVE

PERIOD = 24.0
CX, CY = 0.5, 0.375   # 640x480 영상 중앙 (x, y 모두 영상 너비로 정규화)


def demo_hand(t: float):
    t = t % PERIOD
    if t < 2.0:                                   # 대기
        return (True, CX, CY, MODE_IDLE, 0)
    if t < 2.04:                                  # 활성화 직후 한 프레임 HOLD
        return (True, CX, CY, MODE_HOLD, 0)
    if t < 6.0:                                   # MOVE: 평면 원 그리기
        w = 2 * math.pi * (t - 2.0) / 4.0
        return (True, CX + 0.12 * math.sin(w), CY + 0.12 * (math.cos(w) - 1.0), MODE_MOVE, 0)
    if t < 9.0:                                   # HEIGHT: y 만 사용 (x 는 일부러 흔들림)
        w = 2 * math.pi * (t - 6.0) / 3.0
        return (True, CX + 0.02 * math.sin(w), CY - 0.10 * math.sin(w), MODE_HEIGHT, 0)
    if t < 9.5:                                   # 그리퍼 전환 중 HOLD (목표 CLOSE)
        return (True, CX, CY, MODE_HOLD, 1)
    if t < 11.0:                                  # 닫은 채로 이동
        return (True, CX + 0.05 * (t - 9.5) / 1.5, CY, MODE_MOVE, 1)
    if t < 11.1:                                  # 짧은 끊김 유예 (약 3프레임)
        return (False, CX + 0.05, CY, MODE_HOLD, 1)
    if t < 12.5:                                  # 다시 잡힘: 필터 초기화로 위치가 달라짐
        return (True, CX + 0.08 + 0.03 * (t - 11.1) / 1.4, CY, MODE_MOVE, 1)
    if t < 13.0:                                  # 정지 제스처 후보 확인 중
        return (True, CX + 0.11, CY, MODE_HOLD, 1)
    if t < 15.0:                                  # 정지 확인 -> IDLE
        return (True, CX + 0.11, CY, MODE_IDLE, 1)
    if t < 16.0:                                  # 손 없음
        return (False, CX + 0.11, CY, MODE_IDLE, 1)
    if t < 16.7:                                  # 인식부 고장: 메시지 없음
        return None
    if t < 17.0:
        return (True, CX, CY, MODE_IDLE, 1)
    if t < 17.5:                                  # 활성화 직후 HOLD + 그리퍼 열기
        return (True, CX, CY, MODE_HOLD, 0)
    if t < 22.0:
        w = 2 * math.pi * (t - 17.5) / 4.5
        return (True, CX + 0.10 * math.sin(w), CY, MODE_MOVE, 0)
    return (True, CX, CY, MODE_IDLE, 0)
