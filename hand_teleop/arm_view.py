"""통합 조작 창 사이드바의 팔 자세 미리보기: /joint_states로 팔을 옆·위 2D 선 그림으로 그린다.

실물·Gazebo 둘 다 같은 토픽이라 그대로 쓴다. 목표(/robot/cmd_raw target_xyz)는 보라 고리로 같이 찍어
"명령은 여기, 팔은 아직 저기"(지연·처짐)가 보이게 한다. 점선 상자 = 명령 노드 작업 공간(params.yaml ws_min/max).
치수는 명령 노드 IK와 같은 ArmModel(URDF 값).
"""
import math
import tkinter as tk

from hand_to_robot.core.kinematics import ArmModel, fk


def chain(joints, m: ArmModel = ArmModel()):
    """관절 5개 → 베이스·어깨·팔꿈치·손목·말단 (x, y, z) [m]. 계산은 kinematics.fk와 같은 식."""
    th1 = joints[0]
    t2, t3, t4 = [(joints[i + 1] - m.offset[i]) / m.sign[i] for i in range(3)]
    a = [t2, t2 + t3, t2 + t3 + t4]
    rz = [(0.0, 0.0), (0.0, m.base_height)]
    for length, ang in zip((m.l2, m.l3, m.tool), a):
        r, z = rz[-1]
        rz.append((r + length * math.cos(ang), z + length * math.sin(ang)))
    return [(m.base_x + r * math.cos(th1), r * math.sin(th1), z) for r, z in rz]


class ArmView(tk.Canvas):
    """왼쪽 = 옆에서(앞 방향 거리 r, 높이 z), 오른쪽 = 위에서(앞 x가 위, 로봇 왼쪽 y가 왼쪽)."""

    R = (-0.06, 0.34)   # 옆 그림 가로 범위 [m]
    Z = (-0.02, 0.38)
    Y = (-0.20, 0.20)   # 위 그림 가로 범위 (로봇 y)

    def __init__(self, master, width, height, colors, ws=((0.10, -0.10, 0.02), (0.20, 0.10, 0.12))):
        super().__init__(master, width=width, height=height, bg=colors["bg"], highlightthickness=0, bd=0)
        self.c, self.ws = colors, ws
        self.w, self.h = width, height
        self.half = (width - 12) // 2

    def _side(self, r, z):
        x0, y0 = 0, 18
        w, h = self.half, self.h - 18
        return (x0 + (r - self.R[0]) / (self.R[1] - self.R[0]) * w, y0 + (1 - (z - self.Z[0]) / (self.Z[1] - self.Z[0])) * h)

    def _top(self, x, y):
        x0, y0 = self.half + 12, 18
        w, h = self.half, self.h - 18
        return (x0 + (1 - (y - self.Y[0]) / (self.Y[1] - self.Y[0])) * w,
                y0 + (1 - (x - self.R[0]) / (self.R[1] - self.R[0])) * h)

    def draw(self, joints, target=None, font=None):
        c = self.c
        self.delete("all")
        for x0, title in ((0, "Side"), (self.half + 12, "Top")):
            self.create_rectangle(x0, 18, x0 + self.half, self.h, fill=c["panel"], outline="")
            self.create_text(x0, 0, text=title, anchor="nw", fill=c["muted"], font=font)
        # 바닥선과 작업 공간(점선)
        self.create_line(*self._side(self.R[0], 0), *self._side(self.R[1], 0), fill=c["line"])
        (x_lo, y_lo, z_lo), (x_hi, y_hi, z_hi) = self.ws
        bx = ArmModel().base_x
        r_lo, r_hi = x_lo - bx, math.hypot(x_hi - bx, y_hi)
        self.create_rectangle(*self._side(r_lo, z_hi), *self._side(r_hi, z_lo), outline=c["line"], dash=(3, 3))
        self.create_rectangle(*self._top(x_hi, y_hi), *self._top(x_lo, y_lo), outline=c["line"], dash=(3, 3))
        if joints is None:
            self.create_text(self.w / 2, self.h / 2 + 9, text="No joint data", fill=c["muted"], font=font)
            return
        pts = chain(joints)
        bx, th1 = pts[0][0], joints[0]
        side = [self._side((x - bx) * math.cos(th1) + y * math.sin(th1), z) for x, y, z in pts]  # 팔 평면 안 거리
        top = [self._top(x, y) for x, y, _ in pts]
        for line in (side, top):
            flat = [v for p in line for v in p]
            self.create_line(*flat, fill=c["arm"], width=4, capstyle="round", joinstyle="round")
            for px, py in line[1:-1]:
                self.create_oval(px - 3, py - 3, px + 3, py + 3, fill=c["panel"], outline=c["arm"], width=2)
            tx, ty = line[-1]
            self.create_oval(tx - 4, ty - 4, tx + 4, ty + 4, fill=c["tip"], outline="")
        if target is not None:
            x, y, z = target
            r = math.hypot(x - bx, y)
            for px, py in (self._side(r, z), self._top(x, y)):
                self.create_oval(px - 6, py - 6, px + 6, py + 6, outline=c["target"], width=2)


if __name__ == "__main__":  # 자체 점검: 말단이 kinematics.fk와 같은지
    m = ArmModel()
    for q in ([0.0, -0.274, 0.256, 1.589, 0.0], [0.6, 0.2, -0.4, 1.0, 0.0], [-1.0, -0.8, 0.9, 0.3, 0.0]):
        tip, ref = chain(q, m)[-1], fk(q, m)
        assert all(abs(a - b) < 1e-9 for a, b in zip(tip, ref)), (tip, ref)
    print("arm_view self-check OK: chain tip == fk")
