"""재개 보호(resume guard): 일시정지 뒤에는 명시적으로 다시 켜기 전까지 조작 모드를 내지 않는다.

CLAUDE.md 4절 안전 규칙 "손 소실, 신뢰도 저하, 위치 튐 → 일시정지. 재개는 클러치 또는 버튼으로만"을 지키기 위한 것.
ROS 없는 순수 Python (ros_node.py가 감싼다). 끊김 규칙은 여기 한 곳에만 둔다(제스처 쪽에 따로 두지 않는다).

    g = ResumeGuard()                     # 시작은 해제 상태
    state = g.update(t, hand, jumped)     # 매 프레임. OPERATE / HOLD / IDLE
    g.arm(hand)                           # 활성화 요청. 손이 보일 때만 무장되고, 그 손의 좌우를 기억한다
    g.disarm("stop gesture")              # 정지 제스처로 해제

hand는 `.handedness`, `.x`, `.y`를 가진 객체(tracker.Hand)이고, 손이 없으면 None.
- OPERATE: 이번 프레임에 조작 모드(MOVE 등)를 내도 된다.
- HOLD: 무장 중 짧은 끊김(유예). 위치를 고정하고 기다린다. 같은 손이 유예 안에 다시 잡히면 OPERATE로 돌아온다.
- IDLE: 해제 상태. 다시 조작하려면 arm()이 필요하다.

짧은 끊김 유예 (2026-12-02 결정): 무장 중 손을 놓쳐도 `grace_frames` 프레임 이하이면서 `grace_s`초 이하이면
HOLD로 기다린다. 그 안에 활성화한 손(좌우 같음)이 놓친 위치에서 `max_jump` 이내로 다시 잡히면 재개한다.
유예를 넘기거나, 다른 위치·반대 손으로 잡히면 해제. 위치 튐(jumped)은 유예 없이 즉시 해제.
grace_frames=0이면 유예 없음(손 소실 즉시 해제).

활성화 제스처(제스처 판별 파트)가 붙기 전까지는 ROS 서비스 /hand/activate가 arm()을 부른다.
제스처가 붙으면 같은 arm()을 제스처 쪽에서 부르면 된다.

auto_resume=True면 무장이 풀리지 않는다(손이 다시 보이면 바로 재개). 시뮬레이션 연동 시험용이고 실물에서는 쓰지 않는다.
그래도 손 소실·튐이 생긴 프레임은 HOLD(유예 중) 또는 IDLE이다.
"""
import math

OPERATE, HOLD, IDLE = "operate", "hold", "idle"


class ResumeGuard:
    def __init__(self, auto_resume: bool = False, grace_frames: int = 2, grace_s: float = 0.1,
                 max_jump: float = 0.1):
        self.auto_resume = auto_resume
        self.grace_frames = grace_frames
        self.grace_s = grace_s
        self.max_jump = max_jump
        self.armed = auto_resume
        self.side: int | None = None                 # 활성화한 손의 좌우. None이면 아무 손
        self.last: tuple[float, float] | None = None  # 마지막으로 본 위치. None이면 유예 불가(해제 뒤 등)
        self.t_seen = 0.0                            # 마지막으로 손을 본 시각
        self.lost_n = 0                              # 연속으로 손을 놓친 프레임 수
        self.reason = ""                             # 마지막 해제 이유 (로그용)

    def release(self, reason: str):
        """손 소실·튐·겹침으로 인한 해제(유예 없음). auto_resume이면 무장은 유지한다(손이 다시 보이면 재개).
        노드가 두 손 겹침(tracker.ambiguous) 때 부른다.
        정지(disarm) 뒤에는 auto_resume이어도 무장하지 않는다(정지 뒤 손을 내렸다 올리면 재개되던 버그, 12/3 손 시험)."""
        self.armed = self.armed and self.auto_resume
        self.side = None
        self.last = None
        self.reason = reason

    def disarm(self, reason: str = "stop"):
        """명시적 정지(정지 제스처, 정지 버튼). auto_resume이어도 해제하고, 다시 arm()해야 조작한다."""
        self.release(reason)
        self.armed = False

    def update(self, t: float, hand, jumped: bool = False) -> str:
        """매 프레임 호출. t는 프레임 시각(초). OPERATE / HOLD / IDLE을 돌려준다."""
        if hand is not None and self.side is not None and hand.handedness != self.side:
            hand = None  # 활성화한 손이 아니면 손 소실로 본다
        if hand is None:
            self.lost_n += 1
            if (self.armed and self.last is not None and self.lost_n <= self.grace_frames
                    and t - self.t_seen <= self.grace_s):
                return HOLD
            if self.last is not None:
                self.release("hand lost" if self.grace_frames == 0 else "hand lost longer than grace")
            return IDLE

        after_dropout = self.lost_n > 0 and self.last is not None
        self.lost_n = 0
        if jumped:
            self.release("jump")
            return IDLE
        if after_dropout and math.hypot(hand.x - self.last[0], hand.y - self.last[1]) > self.max_jump:
            self.release("moved during dropout")
            return IDLE
        self.last = (hand.x, hand.y)
        self.t_seen = t
        return OPERATE if self.armed else IDLE

    def arm(self, hand) -> bool:
        """활성화 요청. 손이 보일 때만 무장하고 그 손의 좌우를 기억한다. 무장 상태를 돌려준다."""
        if hand is not None:
            self.armed = True
            self.side = hand.handedness
        return self.armed


if __name__ == "__main__":
    from collections import namedtuple
    H = namedtuple("H", "handedness x y")
    R, L = H(2, 0.5, 0.5), H(1, 0.5, 0.5)
    dt = 1 / 30

    def run(g, seq, t0=0.0):
        """seq: 프레임별 hand(또는 None, 또는 (hand, jumped)). 상태 목록을 돌려준다."""
        out = []
        for i, f in enumerate(seq):
            hand, jumped = f if isinstance(f, tuple) and not isinstance(f, H) else (f, False)
            out.append(g.update(t0 + i * dt, hand, jumped))
        return out

    # 1. 시작은 해제: 손이 보여도 조작 안 함. 손이 없을 때 활성화 요청은 거부
    g = ResumeGuard()
    assert run(g, [R]) == [IDLE]
    assert g.arm(None) is False and g.update(0.1, R) == IDLE
    # 2. 손이 보일 때 활성화 → 조작
    assert g.arm(R) is True
    assert run(g, [R, R]) == [OPERATE, OPERATE]
    # 3. 유예 성공: 1~2프레임 끊김 → HOLD 뒤 재개
    g = ResumeGuard(); g.update(0, R); g.arm(R)
    assert run(g, [R, None, R]) == [OPERATE, HOLD, OPERATE]
    assert run(g, [R, None, None, R]) == [OPERATE, HOLD, HOLD, OPERATE]
    # 4. 유예 초과: 3프레임 끊김 → 해제, 다시 잡아도 조작 안 함
    assert run(g, [R, None, None, None, R]) == [OPERATE, HOLD, HOLD, IDLE, IDLE]
    assert g.armed is False and "grace" in g.reason
    # 5. 유예 시간 초과: 2프레임이라도 0.1초를 넘기면 해제 (프레임이 느릴 때)
    g = ResumeGuard(); g.update(0, R); g.arm(R)
    assert g.update(0.0, R) == OPERATE and g.update(0.08, None) == HOLD and g.update(0.16, None) == IDLE
    # 6. 반대 손: 무장 중 반대 손만 보이면 손 소실로 보고, 유예를 넘기면 해제
    g = ResumeGuard(); g.update(0, R); g.arm(R)
    assert run(g, [R, L, R]) == [OPERATE, HOLD, OPERATE]
    assert run(g, [R, L, L, L]) == [OPERATE, HOLD, HOLD, IDLE]
    assert g.side is None  # 해제 뒤에는 아무 손이나 다시 활성화할 수 있다
    g.update(0, L); assert g.arm(L) and g.update(0, L) == OPERATE
    # 7. 유예 중 다른 위치에서 잡히면 해제 (다른 사람 손 등)
    g = ResumeGuard(); g.update(0, R); g.arm(R)
    assert run(g, [R, None, H(2, 0.7, 0.5)]) == [OPERATE, HOLD, IDLE]
    # 8. 위치 튐 → 유예 없이 즉시 해제
    g = ResumeGuard(); g.update(0, R); g.arm(R)
    assert run(g, [R, (R, True), R]) == [OPERATE, IDLE, IDLE] and g.reason == "jump"
    # 9. grace_frames=0: 손 소실 즉시 해제 (v0.1.1 동작)
    g = ResumeGuard(grace_frames=0); g.update(0, R); g.arm(R)
    assert run(g, [R, None, R]) == [OPERATE, IDLE, IDLE]
    # 10. 해제 상태에서 손 소실은 HOLD가 아니라 IDLE
    g = ResumeGuard()
    assert run(g, [R, None, R]) == [IDLE, IDLE, IDLE]
    # 11. 정지 제스처: disarm() → 다음 프레임부터 IDLE, 다시 arm() 전까지 조작 안 함
    g = ResumeGuard(); g.update(0, R); g.arm(R)
    assert g.update(0, R) == OPERATE
    g.disarm("stop gesture")
    assert g.update(dt, R) == IDLE and g.reason == "stop gesture" and g.side is None
    # 12. auto_resume이어도 명시적 정지(disarm)는 해제하고, arm() 전까지 조작하지 않는다
    a = ResumeGuard(auto_resume=True)
    assert a.update(0, R) == OPERATE
    a.disarm("stop gesture")
    assert a.update(dt, R) == IDLE and a.update(2 * dt, R) == IDLE
    for i in range(5):                       # 정지 뒤 손을 내렸다(유예 초과) 다시 올려도 해제 유지
        a.update((2 + i) * dt, None)
    assert not a.armed and a.update(8 * dt, R) == IDLE
    a.arm(R)
    assert a.update(9 * dt, R) == OPERATE
    # 13. auto_resume: 손이 보이면 조작, 짧은 끊김은 HOLD, 길게 놓쳐도 다시 보이면 조작
    a = ResumeGuard(auto_resume=True)
    assert run(a, [R, None, R]) == [OPERATE, HOLD, OPERATE]
    assert run(a, [R, None, None, None, None, R]) == [OPERATE, HOLD, HOLD, IDLE, IDLE, OPERATE]
    assert run(a, [R, (R, True), R]) == [OPERATE, IDLE, OPERATE]
    print("clutch self-check OK")
