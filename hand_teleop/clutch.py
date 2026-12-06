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

겹침 대기 (2026-12-03): 두 손이 겹쳐 조작 손을 구분할 수 없으면(노드가 overlap() 호출) 위치 유예로는 재개하지 않는다.
그 사이 두 손이 서로를 지나가면 명령 손으로 재개되기 때문이다. 대신 HOLD로 `overlap_s`초까지 기다리고,
조작 손 좌우 라벨을 가진 손이 조작 손 쪽에서 `overlap_frames` 프레임 연속 확인되면 재개한다(_overlap_step 참고).

활성화 제스처(제스처 판별 파트)가 붙기 전까지는 ROS 서비스 /hand/activate가 arm()을 부른다.
제스처가 붙으면 같은 arm()을 제스처 쪽에서 부르면 된다.

auto_resume=True면 무장이 풀리지 않는다(손이 다시 보이면 바로 재개). 시뮬레이션 연동 시험용이고 실물에서는 쓰지 않는다.
그래도 손 소실·튐이 생긴 프레임은 HOLD(유예 중) 또는 IDLE이다.
"""
import math

OPERATE, HOLD, IDLE = "operate", "hold", "idle"


class ResumeGuard:
    def __init__(self, auto_resume: bool = False, grace_frames: int = 2, grace_s: float = 0.1,
                 max_jump: float = 0.1, overlap_frames: int = 5, overlap_s: float = 3.0,
                 overlap_near: float = 1.0, edge_margin: float = 0.08, lost_wait_s: float = 1.2):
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
        # 겹침 대기: 두 손이 겹치면 HOLD로 overlap_s초까지 기다리고, 조작 손 좌우 라벨의 손이 겹치기 전 위치 근처에서
        # overlap_frames 프레임 연속 확인되면 재개한다. overlap_frames=0이면 겹치는 즉시 해제.
        self.overlap_frames = overlap_frames
        self.overlap_s = overlap_s
        # 조작 손만 사라졌을 때 겹침 대기로 볼 조건: 직전 조작 손 위치가 화면 가장자리(edge_margin) 밖이고
        # 명령 손에서 overlap_near 이내일 것. 아니면 일반 손 소실(화면 밖 이탈, 12/6 시험 의견 ③).
        # overlap_near 기본 1.0 = 거리 조건 사실상 끔(12/7 손 시험, loss_is_overlap 설명)
        self.overlap_near = overlap_near
        self.edge_margin = edge_margin
        # 겹침 없이 조작 손만 놓친 경우(다른 손은 보임)의 대기 시간. 진짜 겹침(overlap_s)보다 짧게:
        # 화면 안 순간 손실은 1초 안에 다시 잡히고, 화면 밖으로 뺐다 넣는 동작은 그보다 길다(12/7 손 시험)
        self.lost_wait_s = lost_wait_s
        self.ov_max = overlap_s
        self.ov_t0: float | None = None              # 겹침 대기 시작 시각. None이면 대기 중 아님
        self.ov_ref: tuple[float, float] | None = None  # 겹치기 직전 조작 손 위치
        self.ov_other: tuple[float, float] | None = None  # 겹치기 직전 다른 손(명령 손) 위치. 모르면 None
        self.ov_n = 0                                # 연속 확인 프레임 수
        self.confirmed = None                        # 이번 프레임에 확인된 손 (노드가 tracker.follow()에 넘김)

    @property
    def overlapping(self) -> bool:
        return self.ov_t0 is not None

    def overlap(self, t: float, other: tuple[float, float] | None = None, max_s: float | None = None):
        """두 손 겹침(tracker.ambiguous) 또는 다른 손이 보이는데 조작 손을 놓침. 겹침 대기를 시작하거나, 대기를 못 하면(좌우 미고정, 기능 끔) 바로 해제한다.
        위치만으로는 겹친 뒤 어느 손이 조작 손인지 모르므로(유예 중 두 손이 서로를 지나감), 좌우 라벨로 다시 확인한다.
        other: 겹치기 직전 명령 손 위치(tracker.other_pos). 확인할 손이 이쪽보다 조작 손 쪽에 있어야 한다.
        max_s: 이번 대기의 최대 시간. 기본 overlap_s. 조작 손만 놓친 경우 노드가 lost_wait_s를 넘긴다."""
        if self.overlapping or self.last is None:
            return
        if self.side is None or self.overlap_frames <= 0:
            self.release("hands overlapped")
            return
        self.ov_t0, self.ov_ref, self.ov_other, self.ov_n = t, self.last, other, 0
        self.ov_max = self.overlap_s if max_s is None else max_s

    def _overlap_step(self, t: float, cand) -> str:
        """겹침 대기 중 한 프레임. cand = 조작 손 좌우 라벨을 가진 유일한 손(다른 손과 떨어져 있음), 없으면 None.
        라벨에 더해 위치도 맞아야 한다: 겹치기 전 명령 손 자리보다 조작 손 자리에 더 가까울 것(조작 손 쪽).
        교차했다가 원래 자리로 돌아오면 재개, 교차한 채 멈추거나 라벨이 함께 뒤바뀌면 확인 안 됨 → 해제."""
        if t - self.ov_t0 > self.ov_max:
            self.release(f"hands overlapped, control hand not confirmed in {self.ov_max}s")
            return IDLE
        near = self.on_control_side(cand)
        self.ov_n = self.ov_n + 1 if near else 0
        if self.ov_n >= self.overlap_frames:
            # 확인됨. 이번 프레임까지 HOLD, 노드가 이 손을 추적하게 한 뒤 다음 프레임부터 OPERATE
            self.ov_t0 = None
            self.last, self.t_seen, self.lost_n = (cand.x, cand.y), t, 0
            self.confirmed = cand
        return HOLD

    def loss_is_overlap(self, other: tuple[float, float] | None, y_max: float) -> bool:
        """조작 손만 사라지고 다른 손은 보일 때, 겹침(가려짐)으로 기다릴지 판단한다. 아니면 일반 손 소실.
        - 직전 위치가 화면 가장자리(edge_margin) 안: 화면 밖으로 나간 것 → 일반 손 소실.
          겹침으로 보면 대기 중 손이 조작 손 쪽으로 다시 들어올 때 자동 재개된다(자동 재개 금지 원칙 위반, 12/6 의견 ③).
          단 빠르게 빼면 가장자리에 닿기 전에 놓치므로(12/7 손 시험: 0.28에서 놓침) 이 조건만으로는 못 막는다.
          그 경우는 대기 시간(lost_wait_s 1.2초)으로 막는다: 뺐다 다시 넣으면 그보다 오래 걸린다(1.8초).
        - 그 밖(화면 안에서 놓침)은 명령 손에서 overlap_near 이내면 겹침 대기: 라벨·조작 손 쪽·명령 손과 분리를
          5프레임 확인해야 재개되므로 다른 손으로 넘어가지 않는다. 기본 1.0(사실상 거리 조건 없음).
          12/7 손 시험: 빠르게 움직이면 MediaPipe가 조작 손을 최대 약 0.7초 놓치고 그사이 0.19까지 이동한 뒤 다시 잡았다.
          처음 기본값 0.35에서는 두 손이 그보다 떨어져 있을 때 이런 순간 손실이 IDLE이 됐고(120초에 3번),
          거리 조건을 끄자 손실 8번이 모두 같은 손으로 재개됐다(IDLE 0, 다른 손 전환 0). 짧은 끊김 유예(놓친 자리
          0.1 이내)로는 이 경우를 받을 수 없다. 순간 손실은 재개까지(확인 5프레임 포함) 0.1~1.0초였다.
        y_max: 영상 높이/너비(정규화 좌표의 y 최댓값)."""
        if self.last is None or other is None:
            return False
        x, y = self.last
        m = self.edge_margin
        if x < m or x > 1 - m or y < m or y > y_max - m:
            return False
        return math.hypot(x - other[0], y - other[1]) <= self.overlap_near

    def on_control_side(self, cand) -> bool:
        """겹침 대기 확인 조건: 조작 손 라벨이고, 겹치기 전 명령 손 자리보다 조작 손 자리에 더 가깝다."""
        if cand is None or cand.handedness != self.side or self.ov_ref is None:
            return False
        d_ref = math.hypot(cand.x - self.ov_ref[0], cand.y - self.ov_ref[1])
        if self.ov_other is not None:
            d_other = math.hypot(cand.x - self.ov_other[0], cand.y - self.ov_other[1])
            # 명령 손 자리에서도 2*max_jump(0.2) 이상 떨어져야 한다. 손이 하나로 합쳐져 잡힌 교차 도중 프레임에서
            # 재개되지 않게(12/3 손 시험: 한 손만 보일 때 0.48 위치에서 재개 → 곧 다시 겹침)
            return d_ref < d_other and d_other >= 2 * self.max_jump
        return d_ref <= 2 * self.max_jump  # 명령 손 위치를 모르면 원래 자리 근처만

    def release(self, reason: str):
        """손 소실·튐·겹침으로 인한 해제(유예 없음). auto_resume이면 무장은 유지한다(손이 다시 보이면 재개).
        노드가 두 손 겹침(tracker.ambiguous) 때 부른다.
        정지(disarm) 뒤에는 auto_resume이어도 무장하지 않는다(정지 뒤 손을 내렸다 올리면 재개되던 버그, 12/3 손 시험)."""
        self.armed = self.armed and self.auto_resume
        self.ov_t0 = None
        self.side = None
        self.last = None
        self.reason = reason

    def disarm(self, reason: str = "stop"):
        """명시적 정지(정지 제스처, 정지 버튼). auto_resume이어도 해제하고, 다시 arm()해야 조작한다."""
        self.release(reason)
        self.armed = False

    def update(self, t: float, hand, jumped: bool = False, relabel=None) -> str:
        """매 프레임 호출. t는 프레임 시각(초). OPERATE / HOLD / IDLE을 돌려준다.
        relabel: 겹침 대기 중 확인 후보(tracker.relabel(side)). 대기 중에는 hand 대신 이것만 본다."""
        self.confirmed = None
        if self.overlapping:
            return self._overlap_step(t, relabel)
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
            self.ov_t0 = None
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
    # 14. 겹침 대기: HOLD로 기다리다 조작 손 라벨의 손이 원래 자리 근처에서 5프레임 확인되면 재개
    Rn, Lfar = H(2, 0.35, 0.5), H(1, 0.8, 0.5)       # 조작 손 0.5, 명령 손 0.7에서 겹침 → 조작 손이 0.35로 돌아옴
    g = ResumeGuard()
    g.arm(R)
    assert run(g, [R]) == [OPERATE]
    g.overlap(dt, other=(0.7, 0.5))
    assert g.overlapping
    st = [g.update((2 + i) * dt, None, relabel=c) for i, c in enumerate([None, None, Rn, Rn, Rn, Rn, Rn])]
    assert st == [HOLD] * 7 and g.confirmed is Rn and not g.overlapping
    assert g.update(9 * dt, Rn) == OPERATE
    # 14b. 교차 도중 합쳐진 한 손(명령 손 자리에서 0.2 미만)으로는 재개하지 않는다
    g = ResumeGuard()
    g.arm(R)
    run(g, [R])
    g.overlap(dt, other=(0.64, 0.5))
    mid = H(2, 0.48, 0.5)
    assert [g.update((2 + i) * dt, None, relabel=mid) for i in range(8)] == [HOLD] * 8 and g.overlapping
    # 17. 조작 손만 사라짐: 명령 손 가까이(가려짐)면 겹침 대기, 가장자리(화면 밖 이탈)·멀면 일반 손 소실 (12/6 의견 ③)
    g = ResumeGuard()
    g.arm(R)
    run(g, [H(2, 0.45, 0.4)])
    assert g.loss_is_overlap((0.70, 0.4), 0.75)                 # 0.25 떨어짐: 교차 중 가려짐
    assert g.loss_is_overlap((0.90, 0.4), 0.75)                 # 0.45: 화면 안 순간 손실도 겹침 대기(기본 거리 조건 끔)
    g.overlap_near = 0.35
    assert not g.loss_is_overlap((0.90, 0.4), 0.75)             # 거리 조건을 켜면 멀다 → 일반 손 소실
    g.overlap_near = 1.0
    assert not g.loss_is_overlap(None, 0.75)                    # 명령 손 위치 모름
    # 조작 손만 놓친 대기는 lost_wait_s(1.2초)까지: 화면 밖으로 뺐다 1.8초 뒤 들어오면 재개 안 됨
    g2 = ResumeGuard()
    g2.arm(R)
    run(g2, [H(2, 0.3, 0.4)])
    g2.overlap(1.0, other=(0.8, 0.4), max_s=g2.lost_wait_s)
    assert g2.update(1.0 + 1.3, None, False) == IDLE and not g2.armed
    g2.arm(R)
    run(g2, [H(2, 0.3, 0.4)])
    g2.overlap(5.0, other=(0.8, 0.4))                            # 진짜 겹침은 overlap_s(3초)
    assert g2.update(5.0 + 1.3, None, False) == HOLD and g2.armed
    run(g, [H(2, 0.04, 0.4)])
    assert not g.loss_is_overlap((0.30, 0.4), 0.75)             # 왼쪽 가장자리: 화면 밖 이탈
    run(g, [H(2, 0.5, 0.72)])
    assert not g.loss_is_overlap((0.6, 0.6), 0.75)              # 아래 가장자리(손 내림)
    # 15. 라벨이 반대 손이거나 원래 자리에서 멀면 확인 안 됨 → overlap_s 넘으면 해제 (여기서는 1초 = 30프레임)
    g = ResumeGuard(overlap_s=1.0)
    g.arm(R)
    run(g, [R])
    g.overlap(dt, other=(0.7, 0.5))
    seq = [L, H(2, 0.8, 0.5), Rn, Lfar] * 8          # 반대 라벨, 명령 손 쪽의 조작 손 라벨: 연속 5프레임이 안 됨
    st = [g.update((2 + i) * dt, None, relabel=c) for i, c in enumerate(seq)]
    assert st[:29] == [HOLD] * 29 and st[-1] == IDLE and not g.armed and "not confirmed" in g.reason
    # 16. overlap_frames=0이면 겹치는 즉시 해제 (이전 동작)
    g = ResumeGuard(overlap_frames=0)
    g.arm(R)
    run(g, [R])
    g.overlap(dt)
    assert not g.armed and not g.overlapping
    print("clutch self-check OK")
