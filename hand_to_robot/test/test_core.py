import math
import unittest

from hand_to_robot.core.generator import (CommandGenerator, GenParams, HandInput, MODE_HEIGHT,
                                          MODE_HOLD, MODE_IDLE, MODE_MOVE)
from hand_to_robot.core.kinematics import ArmModel, fk, ik
from hand_to_robot.core.scenario import PERIOD, demo_hand

DT = 1.0 / 30.0
CX, CY = 0.5, 0.375


def hand(x=CX, y=CY, mode=MODE_MOVE, grip=0, detected=True, t=0.0):
    return HandInput(detected, x, y, mode, grip, t)


def run(gen, h_fn, t0, n):
    """n 틱 실행. h_fn(i) -> HandInput (rx_time 은 현재 시각으로 채움)"""
    cmd, t = None, t0
    for i in range(n):
        t = t0 + i * DT
        h = h_fn(i)
        h.rx_time = t
        cmd = gen.update(h, t)
    return cmd, t + DT


def fast(**kw):
    base = dict(require_joint_state=False, max_speed=10.0, max_joint_speed=100.0, edge_speed=0.0)  # 가장자리 이동은 EdgeDriveTest 에서만
    base.update(kw)
    return GenParams(**base)


def engaged_gen(**kw):
    """MOVE 로 조작을 시작해 기준점이 잡힌 생성기"""
    g = CommandGenerator(fast(**kw))
    run(g, lambda i: hand(mode=MODE_IDLE), 0, 3)
    run(g, lambda i: hand(mode=MODE_HOLD), 0.1, 1)      # 활성화 직후 한 프레임 HOLD
    run(g, lambda i: hand(), 0.14, 3)                   # MOVE 진입 (기준점 = CX, CY)
    return g


class KinematicsTest(unittest.TestCase):
    def test_roundtrip(self):
        m = ArmModel()
        n = 0
        for x in (0.08, 0.12, 0.16, 0.20, 0.24):
            for y in (-0.10, 0.0, 0.10):
                for z in (0.02, 0.06, 0.10, 0.14):
                    res = ik((x, y, z), m)
                    if res.clamped:
                        continue
                    n += 1
                    for a, b in zip(res.reached, (x, y, z)):
                        self.assertAlmostEqual(a, b, places=6)
        self.assertGreater(n, 25)

    def test_unreachable_is_clamped_and_finite(self):
        res = ik((1.0, 0.0, 0.5), ArmModel())
        self.assertTrue(res.clamped)
        self.assertTrue(all(math.isfinite(v) for v in res.joints))


def _T(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def _R(axis, a):
    c, s_ = math.cos(a), math.sin(a)
    if axis == 'z':
        return [[c, -s_, 0, 0], [s_, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    if axis == 'y':
        return [[c, 0, s_, 0], [0, 1, 0, 0], [-s_, 0, c, 0], [0, 0, 0, 1]]
    return [[1, 0, 0, 0], [0, c, -s_, 0], [0, s_, c, 0], [0, 0, 0, 1]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def urdf_fk(q):
    """omx_f URDF(omx_f_arm.urdf.xacro, omx_f.urdf.xacro)의 joint origin/axis 를 그대로 옮긴 독립 FK"""
    M = _T(0, 0, 0)
    for step in (_T(-0.01125, 0, 0.034), _R('z', q[0]), _T(0, 0, 0.0635), _R('y', q[1]),
                 _T(0.0415, 0, 0.11315), _R('y', q[2]), _T(0.162, 0, 0), _R('y', q[3]),
                 _T(0.0287, 0, 0), _R('x', q[4]), _T(0.09193, -0.0016, 0)):
        M = _mul(M, step)
    return (M[0][3], M[1][3], M[2][3]), (M[0][0], M[1][0], M[2][0])


class UrdfModelTest(unittest.TestCase):
    def test_fk_matches_urdf_chain(self):
        import random
        rnd = random.Random(1)
        m = ArmModel()
        for _ in range(300):
            q = [rnd.uniform(-1.5, 1.5) for _ in range(4)] + [0.0]
            p_urdf, _ = urdf_fk(q)
            self.assertLess(math.dist(p_urdf, fk(q, m)), 0.002)   # 말단 y 1.6mm 오프셋은 모델에서 무시

    def test_ik_result_through_urdf_chain_points_down(self):
        m = ArmModel()
        n = 0
        for x in (0.10, 0.15, 0.20):
            for y in (-0.08, 0.0, 0.08):
                for z in (0.03, 0.08, 0.12):
                    r = ik((x, y, z), m)
                    if r.clamped:
                        continue
                    n += 1
                    p, xdir = urdf_fk(r.joints)
                    self.assertLess(math.dist(p, (x, y, z)), 0.002)
                    self.assertAlmostEqual(xdir[2], -1.0, places=6)   # 말단이 수직 하향
        self.assertGreater(n, 15)

    def test_reach_matches_product_spec(self):
        m = ArmModel()
        self.assertAlmostEqual(m.l2 + m.l3 + m.tool, 0.40, delta=0.01)   # 제품 사양: 도달 거리 약 400mm

    def test_default_workspace_is_fully_reachable_with_tool_down(self):
        p = GenParams()
        for x in (p.ws_min[0], p.ws_max[0]):
            for y in (p.ws_min[1], 0.0, p.ws_max[1]):
                for z in (p.ws_min[2], p.ws_max[2]):
                    r = ik((x, y, z), p.arm)
                    self.assertFalse(r.clamped, (x, y, z))
        self.assertFalse(ik(p.home_xyz, p.arm).clamped)

    def test_ik_joints_within_limits(self):
        p = GenParams()
        for x in (0.10, 0.16, 0.22):
            for z in (0.02, 0.07, 0.12):
                r = ik((x, 0.0, z), p.arm)
                for v, (lo, hi) in zip(r.joints, p.arm.limits):
                    self.assertGreaterEqual(v, lo - 1e-9)
                    self.assertLessEqual(v, hi + 1e-9)


class TeamRuleTest(unittest.TestCase):
    def test_timeout_default_is_0_2s(self):
        self.assertEqual(GenParams().timeout_s, 0.2)

    def test_stale_after_0_2s_holds(self):
        g = engaged_gen()
        h = hand(x=0.6)
        h.rx_time = 1.0
        self.assertNotEqual(g.update(h, 1.15).state, 'TIMEOUT')   # 0.15초: 아직 정상
        self.assertEqual(g.update(h, 1.25).state, 'TIMEOUT')      # 0.25초: 인식부 고장
        cmd = g.update(None, 1.30)                                # 메시지가 한 번도 없어도
        self.assertTrue(cmd.hold)

    def test_after_timeout_recovery_relatches(self):
        g = engaged_gen()
        moved, t = run(g, lambda i: hand(x=0.4), 1.0, 5)
        stale = hand(x=0.4)
        stale.rx_time = t - 1.0
        self.assertEqual(g.update(stale, t).state, 'TIMEOUT')
        back, _ = run(g, lambda i: hand(x=0.1, y=0.7), t + DT, 1)  # 복구 첫 메시지가 MOVE, 위치는 전혀 다름
        for a, b in zip(moved.target, back.target):
            self.assertAlmostEqual(a, b, places=6)

    def test_no_confidence_field_is_used(self):
        self.assertFalse(hasattr(HandInput(True, 0, 0, 1, 0, 0), 'confidence'))

    def test_idle_and_hold_hold_position_and_keep_publishing(self):
        g = CommandGenerator(fast())
        idle, _ = run(g, lambda i: hand(mode=MODE_IDLE, x=0.5 + 0.01 * i), 0, 10)
        self.assertEqual((idle.state, idle.hold), ('IDLE', True))
        for a, b in zip(idle.target, g.p.home_xyz):
            self.assertAlmostEqual(a, b, places=9)
        self.assertEqual(len(idle.joints), 5)                      # 30Hz 발행용 값이 계속 채워진다
        hold, _ = run(g, lambda i: hand(mode=MODE_HOLD), 1.0, 5)
        self.assertEqual((hold.state, hold.hold), ('HOLD', True))

    def test_hand_not_detected_does_not_use_xy(self):
        g = engaged_gen()
        cmd, _ = run(g, lambda i: hand(x=0.9, y=0.1, detected=False), 1.0, 5)   # mode 가 MOVE 여도
        self.assertEqual(cmd.state, 'HOLD')
        for a, b in zip(cmd.target, g.p.home_xyz):
            self.assertAlmostEqual(a, b, places=9)


class MappingTest(unittest.TestCase):
    def test_user_right_is_image_left_and_maps_to_robot_minus_y(self):
        g = engaged_gen()
        cmd, _ = run(g, lambda i: hand(x=CX - 0.1), 1.0, 5)       # 사용자 오른쪽으로 이동 = x 감소
        self.assertEqual(cmd.state, 'TRACKING')
        self.assertAlmostEqual(cmd.target[1] - g.p.home_xyz[1], -0.05, places=4)   # gain_xy 0.5 * 0.1
        self.assertAlmostEqual(cmd.target[0], g.p.home_xyz[0], places=4)
        self.assertAlmostEqual(cmd.target[2], g.p.home_xyz[2], places=4)

    def test_mirror_x_false(self):
        g = engaged_gen(mirror_x=False)
        cmd, _ = run(g, lambda i: hand(x=CX - 0.1), 1.0, 5)
        self.assertAlmostEqual(cmd.target[1] - g.p.home_xyz[1], 0.05, places=4)

    def test_screen_up_moves_forward(self):
        g = engaged_gen()
        cmd, _ = run(g, lambda i: hand(y=CY - 0.04), 1.0, 5)
        self.assertAlmostEqual(cmd.target[0] - g.p.home_xyz[0], 0.02, places=4)

    def test_height_mode_uses_y_only(self):
        g = engaged_gen()
        run(g, lambda i: hand(mode=MODE_HEIGHT), 1.0, 2)           # MOVE -> HEIGHT: 기준점 재설정
        cmd, _ = run(g, lambda i: hand(mode=MODE_HEIGHT, x=0.9, y=CY - 0.04), 1.1, 5)   # x 는 크게 바뀌어도 무시
        self.assertAlmostEqual(cmd.target[2] - g.p.home_xyz[2], 0.016, places=4)   # gain_z 0.4 * 0.04
        self.assertAlmostEqual(cmd.target[0], g.p.home_xyz[0], places=4)
        self.assertAlmostEqual(cmd.target[1], g.p.home_xyz[1], places=4)

    def test_move_height_switch_relatches(self):
        g = engaged_gen()
        before, t = run(g, lambda i: hand(x=0.45), 1.0, 5)
        after, _ = run(g, lambda i: hand(x=0.45, y=0.1, mode=MODE_HEIGHT), t, 1)
        for a, b in zip(before.target, after.target):
            self.assertAlmostEqual(a, b, places=6)

    def test_idle_to_move_relatches(self):
        g = engaged_gen()
        before, t = run(g, lambda i: hand(x=0.45), 1.0, 5)
        run(g, lambda i: hand(mode=MODE_IDLE, x=0.9), t, 3)
        after, _ = run(g, lambda i: hand(x=0.1, y=0.6), t + 0.2, 1)   # 전혀 다른 위치에서 MOVE
        for a, b in zip(before.target, after.target):
            self.assertAlmostEqual(a, b, places=6)

    def test_hold_to_move_relatches_after_short_dropout(self):
        # 팀 규칙: 짧은 끊김(hand_detected=false + HOLD) 뒤 MOVE 로 돌아오면 기준점을 다시 잡는다
        g = engaged_gen()
        before, t = run(g, lambda i: hand(x=0.45), 1.0, 5)
        run(g, lambda i: hand(mode=MODE_HOLD, detected=False, x=0.45), t, 3)
        after, _ = run(g, lambda i: hand(x=0.52, y=0.4), t + 0.1, 1)   # 필터 초기화로 위치가 달라짐
        self.assertEqual(after.state, 'TRACKING')
        for a, b in zip(before.target, after.target):
            self.assertAlmostEqual(a, b, places=6)
        more, _ = run(g, lambda i: hand(x=0.52 - 0.1, y=0.4), t + 0.2, 5)  # 이후엔 새 기준점에서 상대 이동
        self.assertAlmostEqual(more.target[1] - before.target[1], -0.05, places=4)

    def test_rate_limit(self):
        g = CommandGenerator(GenParams(require_joint_state=False, max_speed=0.10, max_joint_speed=100.0))
        _, t = run(g, lambda i: hand(mode=MODE_HOLD), 0, 2)
        _, t = run(g, lambda i: hand(), t, 2)
        prev = g.target
        for i in range(30):
            h = hand(x=0.9, y=0.1)
            h.rx_time = t
            cmd = g.update(h, t)
            self.assertLessEqual(math.dist(cmd.target, prev), 0.10 * DT + 1e-6)
            prev, t = cmd.target, t + DT

    def test_workspace_clamp(self):
        g = engaged_gen()
        cmd, _ = run(g, lambda i: hand(x=0.0, y=0.0), 1.0, 10)
        for v, lo, hi in zip(cmd.target, g.p.ws_min, g.p.ws_max):
            self.assertGreaterEqual(v, lo - 1e-6)
            self.assertLessEqual(v, hi + 1e-6)

    def test_joint_rate_limit(self):
        g = CommandGenerator(GenParams(require_joint_state=False, max_speed=10.0, max_joint_speed=1.0))
        _, t = run(g, lambda i: hand(mode=MODE_HOLD), 0, 2)
        _, t = run(g, lambda i: hand(), t, 2)
        prev = list(g.joints)
        for i in range(20):
            h = hand(x=0.9, y=0.1)
            h.rx_time = t
            cmd = g.update(h, t)
            for a, b in zip(prev, cmd.joints):
                self.assertLessEqual(abs(a - b), 1.0 * DT + 1e-9)
            prev, t = list(cmd.joints), t + DT

    def test_joint_lead_waits_for_slow_arm(self):
        # 팔이 안 따라오면(측정 자세 고정) 명령이 측정 자세보다 max_joint_lead 넘게 앞서지 않는다 (브리지 속도 정지 방지)
        p = GenParams(max_speed=10.0, max_joint_speed=1.0, max_joint_lead=0.3, edge_speed=0.0)
        g = CommandGenerator(p)
        meas = [0.0, 0.1, -0.3, 0.3, 0.0]          # 수직 하향이 아닌 시작 자세
        ee = fk(meas, p.arm)
        t = 0.0
        for i in range(60):
            h = hand(x=0.5 + 0.005 * i, y=0.3)
            h.rx_time = t
            cmd = g.update(h, t, ee, meas)
            t += DT
        self.assertEqual(cmd.state, 'TRACKING')
        lead = max(abs(a - b) for a, b in zip(cmd.joints, meas))
        self.assertLessEqual(lead, 0.3 + 1e-9)
        self.assertGreater(lead, 0.29)              # 멈춘 게 아니라 한도까지는 따라감

    def test_hold_keeps_target_on_sagging_arm(self):
        # 실물 팔이 명령보다 3cm 처져 있어도 HOLD(그리퍼 전환) 뒤 목표가 처진 자세로 내려가지 않는다. IDLE 뒤엔 다시 맞춘다
        p = GenParams(max_speed=10.0, max_joint_speed=100.0, max_joint_lead=0.0, edge_speed=0.0, gripper_lock_s=0.0)
        g = CommandGenerator(p)
        t = [0.0]
        def step(mode, sag=0.03):
            h = hand(mode=mode); h.rx_time = t[0]
            meas = ik(g.target, p.arm).joints if g.target else ik(p.home_xyz, p.arm).joints
            ee = list(fk(meas, p.arm)); ee[2] -= sag
            cmd = g.update(h, t[0], ee, ik(ee, p.arm).joints)
            t[0] += DT
            return cmd
        step(MODE_MOVE)
        z0 = g.target[2]
        for _ in range(5):                          # 그리퍼 전환마다 HOLD -> MOVE
            for _ in range(3): step(MODE_HOLD)
            for _ in range(3): step(MODE_MOVE)
        self.assertAlmostEqual(g.target[2], z0, places=4)
        for _ in range(3): step(MODE_IDLE)
        step(MODE_MOVE)
        self.assertAlmostEqual(g.target[2], z0 - 0.03, places=4)


class GripperTest(unittest.TestCase):
    def test_gripper_follows_message_in_any_mode(self):
        g = CommandGenerator(fast())
        cmd, _ = run(g, lambda i: hand(mode=MODE_HOLD, grip=1), 0, 3)    # 그리퍼 전환 중 HOLD
        self.assertEqual(cmd.state, 'HOLD')
        self.assertEqual(cmd.gripper, 1.0)
        cmd, _ = run(g, lambda i: hand(mode=MODE_IDLE, grip=0), 1.0, 3)
        self.assertEqual(cmd.gripper, 0.0)

    def test_gripper_lock_freezes_position_then_no_jump(self):
        g = engaged_gen(gripper_lock_s=0.6)
        pre, t = run(g, lambda i: hand(x=0.45), 1.0, 5)
        for i in range(10):                                            # 잠금 0.33초: 손이 크게 움직여도 고정
            h = hand(x=0.45 - 0.02 * i, grip=1)
            h.rx_time = t
            cmd = g.update(h, t)
            self.assertEqual(cmd.state, 'GRIPPER_LOCK')
            self.assertEqual(cmd.gripper, 1.0)
            for a, b in zip(pre.target, cmd.target):
                self.assertAlmostEqual(a, b, places=6)
            t += DT
        post, _ = run(g, lambda i: hand(x=0.1, grip=1), t + 0.5, 3)   # 잠금 해제 후에도 점프 없음
        self.assertEqual(post.state, 'TRACKING')
        for a, b in zip(pre.target, post.target):
            self.assertAlmostEqual(a, b, places=6)

    def test_lock_time_is_a_parameter(self):
        g = engaged_gen(gripper_lock_s=0.0)
        run(g, lambda i: hand(x=0.45), 1.0, 3)
        cmd, _ = run(g, lambda i: hand(x=0.45, grip=1), 1.2, 1)
        self.assertEqual(cmd.state, 'TRACKING')


class MiscTest(unittest.TestCase):
    def test_waits_for_joint_state_when_required(self):
        g = CommandGenerator(GenParams(require_joint_state=True))
        cmd = g.update(hand(), 0.0)
        self.assertEqual(cmd.state, 'WAIT_JOINT_STATE')
        self.assertTrue(cmd.hold)
        cmd = g.update(hand(), 0.1, ee_xyz=(0.2, 0.0, 0.15))
        self.assertNotEqual(cmd.state, 'WAIT_JOINT_STATE')

    def test_unknown_mode_is_treated_as_hold(self):
        g = CommandGenerator(fast())
        cmd, _ = run(g, lambda i: hand(mode=9), 0, 3)
        self.assertEqual((cmd.state, cmd.hold), ('HOLD', True))


class ScenarioTest(unittest.TestCase):
    def test_full_demo_is_safe_and_covers_states(self):
        p = GenParams(require_joint_state=False)
        g = CommandGenerator(p)
        seen, prev, t, last, last_rx = set(), None, 0.0, None, 0.0
        while t < 2 * PERIOD:
            s = demo_hand(t)
            if s is not None:
                last = s
                last_rx = t
            h = None if last is None else HandInput(last[0], last[1], last[2], last[3], last[4], last_rx)
            cmd = g.update(h, t)
            seen.add(cmd.state)
            self.assertTrue(all(math.isfinite(q) for q in cmd.joints))
            for q, lo, hi in zip(cmd.target, p.ws_min, p.ws_max):
                self.assertGreaterEqual(q, lo - 1e-6)
                self.assertLessEqual(q, hi + 1e-6)
            if prev is not None:
                self.assertLessEqual(math.dist(cmd.target, prev), p.max_speed * DT + 1e-6)
            prev, t = cmd.target, t + DT
        self.assertTrue({'IDLE', 'HOLD', 'TRACKING', 'GRIPPER_LOCK', 'TIMEOUT'} <= seen, seen)


if __name__ == '__main__':
    unittest.main()


class EdgeDriveTest(unittest.TestCase):
    """화면을 좌우 절반으로 나눠 조작 손은 활성화한 쪽 절반을 쓴다. 손이 그 절반의 가장자리 띠(화면 끝·가운데
    경계선·위·아래) 안에 머물면 그 방향으로 계속 움직인다 (조이스틱식). 배율 0.5면 손을 조금만 움직여도 작업 공간
    끝에 닿으므로 속도를 보는 테스트는 작업 공간을 넓힌다."""

    def engage(self, x, y, **kw):
        g = CommandGenerator(fast(edge_speed=0.03, **kw))
        run(g, lambda i: hand(x=x, y=y, mode=MODE_IDLE), 0, 3)
        run(g, lambda i: hand(x=x, y=y, mode=MODE_HOLD), 0.1, 1)
        run(g, lambda i: hand(x=x, y=y), 0.14, 3)
        return g

    def hold_at(self, g, x, y, secs, t0=1.0):
        cmd, _ = run(g, lambda i: hand(x=x, y=y), t0, int(secs / DT))
        return cmd.target

    def test_middle_of_half_does_not_drift(self):
        g = self.engage(0.75, CY)
        a = self.hold_at(g, 0.75, CY, 1.0)
        b = self.hold_at(g, 0.75, CY, 1.0, t0=2.0)
        for u, v in zip(a, b):
            self.assertAlmostEqual(u, v, places=6)

    def test_image_left_edge_keeps_moving_user_right(self):
        g = self.engage(0.16, CY, ws_min=(0.10, -0.5, 0.02))     # 띠 밖에서 활성화, 속도만 보려고 작업 공간을 넓힘
        # 영상 왼쪽 끝 = 사용자 오른쪽(mirror_x) = 로봇 -y. 띠 끝(깊이 1)에서 0.03 m/s
        a = self.hold_at(g, 0.0, CY, 1.0)
        b = self.hold_at(g, 0.0, CY, 1.0, t0=2.0)
        self.assertAlmostEqual(b[1] - a[1], -0.03, delta=0.002)
        self.assertAlmostEqual(b[0], a[0], places=6)

    def test_stops_at_workspace_and_returning_inward_moves_back_immediately(self):
        g = self.engage(0.16, CY)
        end = self.hold_at(g, 0.0, CY, 3.0)
        self.assertAlmostEqual(end[1], g.p.ws_min[1], places=4)  # 작업 공간 끝에서 멈춤
        back = self.hold_at(g, 0.16, CY, 0.5, t0=4.0)          # 활성화했던 위치로 되돌림
        # 끝에 닿은 뒤로는 기준점이 더 밀리지 않아서, 되돌린 만큼(0.16 x 배율 0.5) 바로 돌아온다
        self.assertAlmostEqual(back[1] - end[1], 0.08, delta=0.002)

    def test_bottom_edge_moves_back_and_half_depth_is_half_speed(self):
        g = self.engage(0.75, 0.70)                            # 아래쪽 띠(0.65~0.75) 절반 깊이
        a = self.hold_at(g, 0.75, 0.70, 1.0)
        b = self.hold_at(g, 0.75, 0.70, 1.0, t0=2.0)
        self.assertAlmostEqual(b[0] - a[0], -0.015, delta=0.002)  # 손 아래 = 로봇 뒤(-x)
        self.assertAlmostEqual(b[1], a[1], places=6)

    def test_center_line_is_the_inner_edge_of_the_control_half(self):
        # 오른손 조작 = 사용자 오른쪽 절반 = 영상 왼쪽 절반(0~0.5). 가운데 경계선 쪽 띠(0.4~0.5)에 손을 두면
        # 사용자 왼쪽(로봇 +y)으로 계속 이동
        g = self.engage(0.25, CY, ws_max=(0.20, 0.5, 0.12))
        a = self.hold_at(g, 0.45, CY, 1.0)
        b = self.hold_at(g, 0.45, CY, 1.0, t0=2.0)
        self.assertAlmostEqual(b[1] - a[1], 0.015, delta=0.002)  # 띠 절반 깊이 = 절반 속도
        # 같은 영상 위치라도 오른쪽 절반(0.5~1)에서 활성화했다면 가운데 경계선은 반대쪽 끝이다
        g2 = self.engage(0.75, CY, ws_min=(0.10, -0.5, 0.02))
        a2 = self.hold_at(g2, 0.55, CY, 1.0)
        b2 = self.hold_at(g2, 0.55, CY, 1.0, t0=2.0)
        self.assertAlmostEqual(b2[1] - a2[1], -0.015, delta=0.002)

    def test_edge_speed_zero_turns_it_off(self):
        g = self.engage(0.10, CY)
        g.p.edge_speed = 0.0
        a = self.hold_at(g, 0.0, CY, 1.0)
        b = self.hold_at(g, 0.0, CY, 1.0, t0=2.0)
        self.assertAlmostEqual(a[1], b[1], places=6)
