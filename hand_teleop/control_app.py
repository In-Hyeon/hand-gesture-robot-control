"""통합 조작 창 (실물 OMX-AI 또는 Gazebo): 로봇 연결 → 준비 자세 → 제어 켜기 → 카메라 + 상태 + 정지를 한 창에서.

    ./run_control.sh                 # 저장소 루트에서. 카메라 바꾸려면 ./run_control.sh -p cam:=4

- 인식 노드(ros_node)는 이 프로세스 안에서 돌고, 미리보기 그림을 OpenCV 창 대신 이 창에 그린다(영상 저장 안 함).
  카메라 위 테두리 색 = 인식 mode. 오른쪽 정보 패널은 한글로 이 창에서 다시 그린다.
- 키: Space·x = 정지(창 어디서든, 버튼 포커스와 무관), a = 조종 시작, o/p = 양손 시험.
- 준비 자세는 제어(명령 노드 + 브리지)가 꺼져 있을 때만: 브리지와 같은 궤적 토픽을 써서 겹치면 안 된다.
- 시뮬 모드: 1단계가 Gazebo 켜기(자기 창), 준비 자세는 건너뜀(토크 없음), 노드는 전부 use_sim_time.
  실물 bringup과 Gazebo가 같이 돌면 controller_manager가 둘이 되어 정지가 나서, 켜져 있으면 모드를 못 바꾼다.
- 로그: 실물 data/real_logs/, 시뮬 data/sim_logs/ ({bringup|gazebo,ready,command,bridge}.log).
- 사이드바 팔 그림: /joint_states(실물·Gazebo 공통)로 그린 자세 + /robot/cmd_raw 목표(보라 고리).
"""
import glob
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
import tkinter.messagebox

import customtkinter as ctk
import cv2
import rclpy
import yaml
from PIL import Image, ImageTk
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from robot_cmd_msgs.msg import RobotCmd
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from hand_teleop import preview_ui
from hand_teleop import control_settings as cs
from hand_teleop.arm_view import ArmView
from hand_teleop.icons import icon
from hand_teleop.safety_panel import FAULT_LABELS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = {False: os.path.join(ROOT, "data", "real_logs"), True: os.path.join(ROOT, "data", "sim_logs")}
GAZEBO = ["ros2", "launch", "open_manipulator_bringup", "omx_f_follower_ai_gazebo.launch.py"]
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]
PARAMS = os.path.join(ROOT, "hand_to_robot", "config", "params.yaml")

# 색: 시원한 종이 바탕 + 잉크, 색은 상태를 뜻할 때만 쓴다
# 다크: 푸른 기가 도는 짙은 슬레이트 3단(바탕 < 면 < 올린 면), 포인트는 청보라 하나, 색은 상태를 뜻할 때만
BG, SURFACE, RAISED, LINE = "#0E0F10", "#141517", "#1E2023", "#2A2C30"
TEXT, MUTED = "#E8EAED", "#8B8F98"
ACCENT, ACCENT_HOVER = "#6D6AF8", "#5B58E6"
RUN, READY, STOP, STOP_HOVER = "#00E693", "#F0B23E", "#E5484D", "#C93A3F"
ZONE = "#16523F"  # RUN을 25%로 RAISED 위에 겹친 색(Tk는 투명도가 없어 미리 섞음): 손 속도 상한까지의 띠
TINT = {RUN: "#122E26", READY: "#362C16", STOP: "#3B1A1E"}  # 상태 판 바탕(상태 색을 어둡게)
FONT = "Noto Sans CJK KR"
SIDE_W = 340

MODE_TEXT = {"MOVE": "손을 따라 이동 중", "HEIGHT": "높이 조절 중", "HOLD": "잠시 멈춤", "IDLE": "조작 손을 찾는 중"}
SIDE_TEXT = {"LEFT": "왼손", "RIGHT": "오른손"}


_icons = {}


def ico(name, color, size):
    """같은 아이콘·색을 다시 만들지 않게 담아 둔다."""
    key = (name, color, size)
    if key not in _icons:
        im = icon(name, color, size * 2)  # HiDPI 화면 대비 2배로 그려 CTkImage가 줄인다
        _icons[key] = ctk.CTkImage(light_image=im, dark_image=im, size=(size, size))
    return _icons[key]


def spawn(name, cmd, sim=False):
    """자식 프로세스를 자기 프로세스 그룹으로 띄운다(ros2 launch의 하위 노드까지 한 번에 끄려고)."""
    os.makedirs(LOGS[sim], exist_ok=True)
    log = open(os.path.join(LOGS[sim], f"{name}.log"), "w")
    # cv2(opencv-python)가 import 때 자기 Qt 플러그인 경로를 넣어서, 그대로 물려주면 Gazebo 창이 안 뜬다
    env = {k: v for k, v in os.environ.items() if not k.startswith("QT_QPA_")}
    return subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(procs):
    """Ctrl+C와 같은 SIGINT로 끄고, 5초 안에 안 꺼지면 SIGKILL."""
    for p in procs:
        if p is not None and p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
    end = time.monotonic() + 5
    for p in procs:
        if p is None:
            continue
        try:
            p.wait(max(0.1, end - time.monotonic()))
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def alive(p):
    return p is not None and p.poll() is None


def gz_running():
    """이 창 밖에서 켠 Gazebo(또는 남은 고아 프로세스)가 있는지. 인자가 정확히 'gz' 'sim'인 프로세스만 센다
    (pgrep -f "gz sim"은 그 글자가 들어간 셸 명령까지 잡는다)."""
    for cmdline in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            argv = open(cmdline, "rb").read().split(b"\0")
        except OSError:
            continue
        if any(os.path.basename(a) == b"gz" and b2 == b"sim" for a, b2 in zip(argv, argv[1:])):
            return True
    return False


class HandThread(threading.Thread):
    """인식 노드를 자체 executor로 돌린다(ros_node.main과 같은 루프)."""

    def __init__(self, cam=None, sim=False):
        super().__init__(daemon=True)
        self.running = True
        self.error = None
        self.sim_time = None  # True/False를 넣으면 다음 루프에서 인식 노드 use_sim_time을 바꾼다
        # 실행 인자(-p cam:=N)보다 앞선다: 설정 화면에서 고른 카메라
        self.overrides = [Parameter("use_sim_time", value=sim)] + (
            [] if cam is None else [Parameter("cam", value=cam)])

    def run(self):
        from hand_teleop.ros_node import HandStateNode
        node = None
        try:
            node = HandStateNode(parameter_overrides=self.overrides)
            ex = SingleThreadedExecutor()
            ex.add_node(node)
            while self.running and rclpy.ok():
                if self.sim_time is not None:  # 노드를 이 스레드에서만 만지려고 여기서 바꾼다
                    node.set_parameters([Parameter("use_sim_time", value=self.sim_time)])
                    self.sim_time = None
                node.step()
                for _ in range(5):
                    ex.spin_once(timeout_sec=0)
        except Exception as exc:  # 카메라 열기 실패 등: 창에 표시
            self.error = str(exc)
        finally:
            if node is not None:
                print(node.summary(), file=sys.stderr)
                node.close()
                node.destroy_node()


class App:
    def __init__(self, root: ctk.CTk):
        self.root = root
        self.bringup = self.ready = self.cmd = self.bridge = None
        self.ready_done = False
        self.joint_t = 0.0
        self.joint_n, self.joint_hz, self.hz_t = 0, 0.0, time.monotonic()
        self.status_t = 0.0
        self.robot = None          # (state, fault 문장)
        self.frame = self.view = None
        self.keys = queue.Queue()
        self.msg_until = 0.0
        cli_cam = next((int(a[5:]) for a in sys.argv if a.startswith("cam:=") and a[5:].isdigit()), 0)
        self.defaults = cs.load_defaults(cli_cam)   # 저장소에 지금 적용된 값(카메라는 실행 인자)
        self.values, self.load_note = cs.load_saved(self.defaults)  # 저장한 값(없으면 기본값)
        self.settings_win = None
        self.sim = False
        self.joints = None         # joint1..5 [rad] 최근 값
        self.target = None         # 명령 노드 목표 말단 [m]
        self.target_t = self.arm_t = 0.0
        with open(PARAMS) as fp:
            p = yaml.safe_load(fp)["command_node"]["ros__parameters"]
        self.ws = (tuple(p["ws_min"]), tuple(p["ws_max"]))

        # 인식 노드의 미리보기 출력을 이 창으로: 카메라 부분만 쓰고(테두리 색 유지), 정보는 오른쪽 열에 한글로
        compose = preview_ui.compose

        def take(cam, v):
            self.view = dict(v)
            return compose(cam, dict(v, fast=False, note=None))[:, :-preview_ui.PANEL_W]

        preview_ui.compose = take
        preview_ui.show = lambda img: setattr(self, "frame", img)
        preview_ui.key = lambda: self.keys.get_nowait() if not self.keys.empty() else 255

        self.node = Node("control_app")
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.stop_cli = self.node.create_client(Trigger, "/robot_safety/stop")
        self.reset_cli = self.node.create_client(Trigger, "/robot_safety/reset")
        self.node.create_subscription(String, "/robot_safety/status", self.on_status, 1)
        self.node.create_subscription(JointState, "/joint_states", self.on_joint, 10)
        self.node.create_subscription(RobotCmd, "/robot/cmd_raw", self.on_cmd, 10)
        self.hand = HandThread(self.values["cam"])
        self.hand.start()
        self.build()

    # ---------------- 화면 ----------------
    def build(self):
        r = self.root
        f = lambda size, weight="normal": ctk.CTkFont(FONT, size, weight)  # noqa: E731
        r.title("손동작 로봇팔 조작")
        r.configure(fg_color=BG)

        # 머리줄: 제목, 단계(연결 → 준비 자세 → 제어), 포트
        head = ctk.CTkFrame(r, fg_color=SURFACE, corner_radius=0, height=64)
        head.pack(fill="x")
        ctk.CTkLabel(head, text="손동작 로봇팔 조작", font=f(17, "bold"), text_color=TEXT).pack(
            side="left", padx=(24, 32), pady=14)
        self.mode_sw = ctk.CTkSegmentedButton(
            head, values=["실물", "시뮬"], command=self.set_mode, height=34, corner_radius=8, font=f(12, "bold"),
            fg_color=RAISED, selected_color=ACCENT, selected_hover_color=ACCENT_HOVER,
            unselected_color=RAISED, unselected_hover_color=LINE, text_color=TEXT)
        self.mode_sw.set("실물")
        self.mode_sw.pack(side="left", padx=(0, 24))
        steps = ctk.CTkFrame(head, fg_color="transparent")
        steps.pack(side="left")
        self.steps = []
        for i, cmd in enumerate((self.connect, self.go_ready, self.toggle_control)):
            if i:
                ctk.CTkFrame(steps, width=24, height=2, fg_color=LINE).pack(side="left", padx=6)
            b = ctk.CTkButton(steps, height=36, corner_radius=8, border_width=1, font=f(13, "bold"),
                              compound="left", command=cmd)
            b.pack(side="left")
            self.steps.append(b)
        ctk.CTkButton(head, text=" 설정", image=ico("sliders", TEXT, 18), compound="left", width=84, height=34,
                      corner_radius=8, fg_color=RAISED, hover_color=LINE, text_color=TEXT, font=f(12, "bold"),
                      command=self.open_settings).pack(side="right", padx=(0, 20))
        ctk.CTkButton(head, text="", image=ico("refresh", MUTED, 18), width=34, height=34, corner_radius=8,
                      fg_color="transparent", hover_color=RAISED, command=self.scan).pack(side="right", padx=(4, 16))
        self.port = ctk.CTkOptionMenu(head, values=["포트 없음"], width=150, height=34, corner_radius=8,
                                      fg_color=RAISED, button_color=RAISED, button_hover_color=LINE,
                                      text_color=TEXT, dropdown_fg_color=RAISED, dropdown_text_color=TEXT,
                                      dropdown_hover_color=LINE, font=f(12), dropdown_font=f(12))
        self.port.pack(side="right")
        self.port_lbl = ctk.CTkLabel(head, text="포트", font=f(12), text_color=MUTED)
        self.port_lbl.pack(side="right", padx=8)
        ctk.CTkFrame(r, height=1, fg_color=LINE, corner_radius=0).pack(fill="x")

        # 아래 상태 표시줄: 연결·신호·제어·카메라를 작게 (전문 도구처럼 한눈에)
        bar = ctk.CTkFrame(r, fg_color=SURFACE, corner_radius=0, height=30)
        bar.pack(side="bottom", fill="x")
        ctk.CTkFrame(r, height=1, fg_color=LINE, corner_radius=0).pack(side="bottom", fill="x")
        self.sb = {}
        for key, side_ in (("robot", "left"), ("joints", "left"), ("control", "left"), ("bridge", "left"),
                           ("logs", "right"), ("filter", "right"), ("camera", "right")):
            lbl = ctk.CTkLabel(bar, text="", font=f(11), text_color=MUTED, compound="left", height=30)
            lbl.pack(side=side_, padx=(16, 0) if side_ == "left" else (0, 16))
            self.sb[key] = lbl

        body = ctk.CTkFrame(r, fg_color="transparent")
        body.pack(fill="both", expand=True)

        # 왼쪽: 카메라 + 안내 한 줄
        left = ctk.CTkFrame(body, fg_color="transparent")
        left.pack(side="left", fill="both", padx=20, pady=20)
        # 처음엔 카메라 크기(픽셀)의 빈 그림: Tk Label의 width/height는 글자 단위라 그림으로 크기를 잡는다
        cam_w, cam_h = int(640 * preview_ui.SCALE), int(480 * preview_ui.SCALE)
        blank = Image.new("RGBA", (cam_w, cam_h), SURFACE)
        mark = icon("hand", LINE, 96)  # 카메라가 열리기 전 자리 표시
        blank.alpha_composite(mark, ((cam_w - 96) // 2, (cam_h - 96) // 2))
        self.blank = ImageTk.PhotoImage(blank.convert("RGB"))
        self.view_lbl = tk.Label(left, image=self.blank, bg=SURFACE, bd=0, highlightthickness=0)
        self.view_lbl.pack()
        self.msg = ctk.CTkLabel(left, text="", font=f(13), text_color=MUTED, anchor="w", justify="left")
        self.msg.pack(fill="x", pady=(10, 0))

        # 오른쪽 열: 상태 → 읽음값 → 정지
        # 사이드바는 각지게, 머리줄 아래부터 창 오른쪽·아래 끝까지 딱 붙인다
        side = ctk.CTkFrame(body, fg_color=SURFACE, corner_radius=0, width=SIDE_W)
        side.pack(side="right", fill="y")
        side.pack_propagate(False)

        self.slab = ctk.CTkFrame(side, fg_color=RAISED, corner_radius=8)
        self.slab.pack(fill="x", padx=16, pady=(16, 0))
        self.state_lbl = ctk.CTkLabel(self.slab, text="", font=f(24, "bold"), text_color=TEXT, anchor="w",
                                      justify="left", wraplength=SIDE_W - 64)
        self.state_lbl.pack(fill="x", padx=18, pady=(16, 0))
        self.sub_lbl = ctk.CTkLabel(self.slab, text="", font=f(13), text_color=TEXT, anchor="w",
                                    justify="left", wraplength=SIDE_W - 64)
        self.sub_lbl.pack(fill="x", padx=18, pady=(2, 16))

        ctk.CTkLabel(side, text="Telemetry", font=f(12, "bold"), text_color=MUTED, anchor="w").pack(
            fill="x", padx=24, pady=(18, 0))
        ctk.CTkFrame(side, height=1, fg_color=LINE).pack(fill="x", padx=24, pady=(6, 0))
        read = ctk.CTkFrame(side, fg_color="transparent")
        read.pack(fill="x", padx=24, pady=(2, 0))
        self.grip_val, self.grip_num, self.grip_bar = self.reading(read, "grip", "Gripper", f)
        self.shaka_val, self.shaka_num, self.shaka_bar = self.reading(read, "hand", "Command hand", f)
        self.speed_val, self.speed_num, track = self.reading(read, "speed", "Hand speed", f, track=True)
        # 상한선(speed_warn)까지를 반투명 초록 띠로 깔고, 그 위에 지금 속도 막대. 막대 끝 = 상한의 2배
        ctk.CTkFrame(track, fg_color=ZONE, corner_radius=5).place(x=0, y=0, relwidth=0.5, relheight=1)
        self.speed_fill = ctk.CTkFrame(track, fg_color=RUN, corner_radius=5)
        # 막대가 띠를 넘어가도 상한 위치가 보이게 띠 끝에 가는 눈금
        self.speed_tick = ctk.CTkFrame(track, width=2, fg_color=MUTED, corner_radius=0)
        self.speed_tick.place(relx=0.5, y=0, relheight=1, anchor="n")
        self.speed_last = None

        ctk.CTkLabel(side, text="Arm pose", font=f(12, "bold"), text_color=MUTED, anchor="w").pack(
            fill="x", padx=24, pady=(22, 0))
        ctk.CTkFrame(side, height=1, fg_color=LINE).pack(fill="x", padx=24, pady=(6, 8))
        scale = ctk.ScalingTracker.get_widget_scaling(side)  # tk.Canvas는 CTk 배율을 안 받아서 직접 곱한다
        self.arm = ArmView(side, int((SIDE_W - 48) * scale), int(170 * scale), ws=self.ws, colors=dict(
            bg=SURFACE, panel=BG, line=LINE, muted=MUTED, arm=TEXT, tip=RUN, target=ACCENT))
        self.arm.pack(padx=24, anchor="w")
        self.arm_font = (FONT, -int(11 * scale))
        self.arm_last = ()
        ctk.CTkLabel(side, text="흰 선 = 팔, 보라 고리 = 명령 목표, 점선 = 작업 공간", font=f(11), text_color=MUTED,
                     anchor="w").pack(fill="x", padx=24, pady=(6, 0))

        actions = ctk.CTkFrame(side, fg_color="transparent")
        actions.pack(side="bottom", fill="x", padx=16, pady=16)
        row = ctk.CTkFrame(actions, fg_color="transparent")
        row.pack(side="bottom", fill="x", pady=(10, 0))
        ctk.CTkButton(row, text="RESET", image=ico("reset", TEXT, 18), compound="left", height=46,
                      corner_radius=8, fg_color=RAISED, hover_color=LINE, text_color=TEXT,
                      font=f(14, "bold"), command=self.on_reset).pack(side="left", fill="x", expand=True, padx=(0, 5))
        ctk.CTkButton(row, text="START", image=ico("play", "#FFFFFF", 16), compound="left", height=46,
                      corner_radius=8, fg_color=ACCENT, hover_color=ACCENT_HOVER, text_color="#FFFFFF",
                      font=f(14, "bold"), command=lambda: self.keys.put(ord("a"))).pack(
            side="left", fill="x", expand=True, padx=(5, 0))
        ctk.CTkButton(actions, text="STOP", image=ico("stop", "#FFFFFF", 26), compound="left", height=84,
                      corner_radius=8, fg_color=STOP, hover_color=STOP_HOVER, text_color="#FFFFFF",
                      font=f(26, "bold"), command=self.on_stop).pack(side="bottom", fill="x")
        ctk.CTkLabel(actions, text="Space 키는 STOP, a 키는 START", font=f(11), text_color=MUTED).pack(
            side="bottom", pady=(0, 8))

        # 버튼 포커스와 관계없이 Space = 정지 (Tk 기본 '버튼 누르기'보다 먼저)
        r.bind_all("<KeyPress>", self.on_key)
        r.protocol("WM_DELETE_WINDOW", self.quit)
        self.scan()
        if self.load_note:
            self.say(self.load_note, error="읽지 못해" in self.load_note, sec=10)
        r.after(15, self.tick)

    def reading(self, parent, icon_name, label, f, track=False):
        top = ctk.CTkFrame(parent, fg_color="transparent")
        top.pack(fill="x", pady=(12, 6))
        ctk.CTkLabel(top, text=f"  {label}", image=ico(icon_name, MUTED, 18), compound="left", font=f(12),
                     text_color=MUTED).pack(side="left")
        val = ctk.CTkLabel(top, text="-", font=f(14, "bold"), text_color=TEXT)
        val.pack(side="right")
        num = ctk.CTkLabel(top, text="", font=f(11), text_color=MUTED)  # 실제 수치(작게)
        num.pack(side="right", padx=(0, 8))
        if track:  # 여러 층을 겹칠 빈 막대 자리
            bar = ctk.CTkFrame(parent, height=10, corner_radius=5, fg_color=RAISED)
            bar.pack(fill="x")
            return val, num, bar
        bar = ctk.CTkProgressBar(parent, height=10, corner_radius=5, fg_color=RAISED, progress_color=RAISED)
        bar.set(0)
        bar.pack(fill="x")
        return val, num, bar

    def scan(self):
        ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
        self.port.configure(values=ports or ["포트 없음"])
        if self.port.get() not in ports:
            self.port.set(ports[-1] if ports else "포트 없음")

    def say(self, text, error=False, sec=8.0):
        self.msg.configure(text=text, text_color=STOP if error else MUTED)
        self.msg_until = time.monotonic() + sec

    # ---------------- 동작 ----------------
    def set_mode(self, label):
        sim = label == "시뮬"
        if sim == self.sim:
            return
        if any(alive(p) for p in (self.bringup, self.ready, self.cmd, self.bridge)):
            self.mode_sw.set("시뮬" if self.sim else "실물")
            return self.say("로봇 연결(또는 Gazebo)과 제어를 끈 뒤에 모드를 바꾸세요.", True)
        self.sim = sim
        self.hand.sim_time = sim
        self.ready_done = False
        self.joints = self.target = None
        state = "disabled" if sim else "normal"
        self.port.configure(state=state)
        self.port_lbl.configure(text_color=LINE if sim else MUTED)
        self.say("시뮬 모드: Gazebo를 켜서 실물 없이 시험합니다. 모터 게인 설정은 쓰지 않습니다." if sim
                 else "실물 모드로 바꿨습니다.", sec=10)

    def connect(self):
        if self.sim:
            if alive(self.bringup):
                stop([self.bringup])
                self.bringup = None
                if gz_running():
                    return self.say("Gazebo를 껐지만 gz sim 프로세스가 남았습니다. 터미널에서 pkill -f 'gz sim' 하세요.", True, 30)
                return self.say("Gazebo를 껐습니다.")
            if gz_running():
                return self.say("다른 곳에서 켠 Gazebo가 돌고 있습니다. 끄고 다시 누르세요(pkill -f 'gz sim').", True, 30)
            self.bringup = spawn("gazebo", GAZEBO, sim=True)
            return self.say("Gazebo를 켜는 중입니다(10~20초). 관절 신호가 들어오면 제어를 켜세요.", sec=20)
        if alive(self.bringup):  # 실물 연결 끊기: 토크가 꺼지면 팔이 내려앉는다
            if not tk.messagebox.askokcancel(
                    "로봇 연결 끊기", "토크가 꺼져 팔이 내려앉을 수 있습니다.\n팔을 받칠 준비가 됐나요?"):
                return
            stop([self.bringup])
            self.bringup, self.ready_done = None, False
            return self.say("로봇 연결을 끊었습니다.")
        port = self.port.get()
        if not port.startswith("/dev/"):
            return self.say("로봇 USB를 꽂고 새로고침을 누르세요.", True)
        if not os.access(port, os.R_OK | os.W_OK):
            return self.say(f"{port}에 접근 권한이 없습니다. 터미널에서 sudo chmod 666 {port} 를 실행하세요.", True, 30)
        self.bringup = spawn("bringup", ["ros2", "launch", "hand_to_robot", "omx_ai_bringup.launch.py",
                                         f"port_name:={port}", *cs.launch_args(self.values)])
        self.ready_done = False
        self.say("로봇에 연결하는 중입니다. 관절 신호가 들어오면 준비 자세를 누르세요.")

    def go_ready(self):
        if self.sim:  # Gazebo는 토크가 없고 시작 자세에서 바로 제어해도 된다
            return
        self.ready = spawn("ready", ["python3", os.path.join(ROOT, "hand_to_robot", "tools", "arm_ready.py")])
        self.say("준비 자세로 이동하는 중입니다(약 10초). 팔 주변을 비워 두세요.", sec=15)

    def toggle_control(self):
        if alive(self.cmd) or alive(self.bridge):
            self.keys.put(ord("x"))  # 인식도 해제
            stop([self.cmd, self.bridge])
            self.cmd = self.bridge = None
            return self.say("제어를 껐습니다. 팔은 마지막 자세를 유지합니다.")
        args = ["--ros-args", "--params-file", PARAMS, *(["-p", "use_sim_time:=true"] if self.sim else [])]
        self.cmd = spawn("command", ["ros2", "run", "hand_to_robot", "command_node", *args,
                                     "-p", "require_joint_state:=true", *cs.ros_args(self.values)], self.sim)
        self.bridge = spawn("bridge", ["ros2", "run", "hand_to_robot", "bridge_node", *args], self.sim)
        self.say("제어를 켜는 중입니다.")

    def restart_hand(self, cam):
        """카메라를 바꿔 인식 노드를 다시 만든다(제어가 꺼져 있을 때만 부른다)."""
        self.hand.running = False
        self.hand.join(timeout=3)
        self.frame = self.view = None
        self.view_lbl.configure(image=self.blank)
        self.hand = HandThread(cam, self.sim)
        self.hand.start()
        self.say(f"카메라를 video{cam}(으)로 바꾸는 중입니다.")  # 앞 카메라의 오류 문장을 지운다

    # ---------------- 설정 ----------------
    def open_settings(self):
        if self.settings_win is not None and self.settings_win.winfo_exists():
            self.settings_win.lift()
            return
        f = lambda size, weight="normal": ctk.CTkFont(FONT, size, weight)  # noqa: E731
        w = self.settings_win = ctk.CTkToplevel(self.root, fg_color=BG)
        w.title("설정")
        w.transient(self.root)
        w.resizable(False, False)
        work = dict(self.values)
        rows = {}

        head = ctk.CTkFrame(w, fg_color=SURFACE, corner_radius=0)
        head.pack(fill="x")
        ctk.CTkLabel(head, text="Settings", font=f(17, "bold"), text_color=TEXT, anchor="w").pack(
            fill="x", padx=24, pady=(16, 0))
        ctk.CTkLabel(head, text="카메라는 바로, Motion은 다음에 제어를 켤 때, Motor gains는 다음에 로봇을 연결할 때 적용됩니다.\n"
                                "적용은 이번 실행에만, 저장은 다음 실행에도 씁니다. 기본값과 다른 값은 보라색입니다.",
                     font=f(12), text_color=MUTED, anchor="w", justify="left").pack(fill="x", padx=24, pady=(2, 16))
        ctk.CTkFrame(w, height=1, fg_color=LINE, corner_radius=0).pack(fill="x")

        body = ctk.CTkFrame(w, fg_color="transparent")
        body.pack(fill="both", padx=24, pady=(8, 0))

        def fmt(k, v):
            return f"{int(v)}" if k.startswith("arm_") else f"{v:.2f}"

        def show(k):
            val, slider = rows[k]
            changed = abs(work[k] - self.defaults[k]) > 1e-9
            val.configure(text=fmt(k, work[k]), text_color=ACCENT if changed else TEXT)
            slider.set(work[k])

        def moved(k, lo, step, v):
            v = lo + round((v - lo) / step) * step  # 간격에 맞춰 반올림
            work[k] = int(round(v)) if k.startswith("arm_") else round(v, 3)
            show(k)

        ctk.CTkLabel(body, text="Camera", font=f(12, "bold"), text_color=MUTED, anchor="w").pack(fill="x", pady=(16, 0))
        ctk.CTkFrame(body, height=1, fg_color=LINE).pack(fill="x", pady=(6, 4))
        cams = {f"video{i}  {name}": i for i, name in cs.cameras()}
        label = {i: t for t, i in cams.items()}
        missing = lambda i: f"video{i}  (연결 안 됨)"  # noqa: E731
        crow = ctk.CTkFrame(body, fg_color="transparent")
        crow.pack(fill="x", pady=(8, 0))
        ctk.CTkLabel(crow, text="Webcam", font=f(13, "bold"), text_color=TEXT).pack(side="left")
        ctk.CTkLabel(crow, text="  손을 찍을 카메라, IR 카메라는 쓰지 않음", font=f(11), text_color=MUTED).pack(side="left")

        def pick(text):
            work["cam"] = cams.get(text, work["cam"])
            show_cam()

        cam_menu = ctk.CTkOptionMenu(body, values=list(cams) or ["카메라 없음"], height=34, corner_radius=8,
                                     fg_color=RAISED, button_color=RAISED, button_hover_color=LINE,
                                     text_color=TEXT, dropdown_fg_color=RAISED, dropdown_text_color=TEXT,
                                     dropdown_hover_color=LINE, font=f(12), dropdown_font=f(12), command=pick)
        cam_menu.pack(fill="x", pady=(6, 0))

        def show_cam():
            cam_menu.set(label.get(work["cam"], missing(work["cam"])))
            cam_menu.configure(text_color=ACCENT if work["cam"] != self.defaults["cam"] else TEXT)

        show_cam()

        for title, spec in (("Motion", cs.MOTION), ("Motor gains  (joints 1–3)", cs.GAINS)):
            ctk.CTkLabel(body, text=title, font=f(12, "bold"), text_color=MUTED, anchor="w").pack(
                fill="x", pady=(16, 0))
            ctk.CTkFrame(body, height=1, fg_color=LINE).pack(fill="x", pady=(6, 4))
            for k, name, unit, lo, hi, step, desc in spec:
                row = ctk.CTkFrame(body, fg_color="transparent")
                row.pack(fill="x", pady=(8, 0))
                ctk.CTkLabel(row, text=name, font=f(13, "bold"), text_color=TEXT).pack(side="left")
                ctk.CTkLabel(row, text=f"  {desc}", font=f(11), text_color=MUTED).pack(side="left")
                ctk.CTkLabel(row, text=unit, font=f(11), text_color=MUTED, width=34, anchor="w").pack(side="right")
                val = ctk.CTkLabel(row, text="", font=f(13, "bold"), width=56, anchor="e")
                val.pack(side="right", padx=(0, 6))
                slider = ctk.CTkSlider(body, from_=lo, to=hi, number_of_steps=round((hi - lo) / step), height=18,
                                       fg_color=RAISED, progress_color=ACCENT, button_color=TEXT,
                                       button_hover_color="#FFFFFF",
                                       command=lambda v, k=k, lo=lo, step=step: moved(k, lo, step, v))
                slider.pack(fill="x", pady=(4, 0))
                rows[k] = (val, slider)
                show(k)

        def reset():
            work.update(self.defaults)
            for k in rows:
                show(k)
            show_cam()

        def apply(keep=False):
            motion = any(work[k] != self.values[k] for k, *_ in cs.MOTION)
            gains = any(work[k] != self.values[k] for k, *_ in cs.GAINS)
            notes = []
            if work["cam"] != self.values["cam"]:
                if alive(self.cmd) or alive(self.bridge):  # 조종 중 카메라가 끊기면 안 된다
                    work["cam"] = self.values["cam"]
                    notes.append("카메라는 제어를 끈 뒤에 바꿀 수 있습니다")
                else:
                    self.restart_hand(work["cam"])
            self.values = dict(work)
            if motion and (alive(self.cmd) or alive(self.bridge)):
                notes.append("Motion 값은 제어를 껐다 켜면 적용됩니다")
            if gains and alive(self.bringup) and not self.sim:
                notes.append("게인은 로봇을 다시 연결하면 적용됩니다")
            if keep:
                try:
                    cs.save(self.values)
                except OSError as exc:
                    self.say(f"설정을 저장하지 못했습니다: {exc}", True, 15)
                    return w.destroy()
            done = "설정을 저장했습니다" if keep else "설정을 적용했습니다(이번 실행만)"
            self.say(". ".join([done] + notes) + ".", sec=15)
            w.destroy()

        foot = ctk.CTkFrame(w, fg_color="transparent")
        foot.pack(fill="x", padx=24, pady=24)
        ctk.CTkButton(foot, text=" 기본값으로", image=ico("reset", TEXT, 16), compound="left", height=40, width=120,
                      corner_radius=8, fg_color=RAISED, hover_color=LINE, text_color=TEXT, font=f(13, "bold"),
                      command=reset).pack(side="left")
        ctk.CTkButton(foot, text="저장", height=40, width=88, corner_radius=8, fg_color=ACCENT,
                      hover_color=ACCENT_HOVER, text_color="#FFFFFF", font=f(13, "bold"),
                      command=lambda: apply(keep=True)).pack(side="right")
        ctk.CTkButton(foot, text="적용", height=40, width=88, corner_radius=8, fg_color=RAISED,
                      hover_color=LINE, text_color=TEXT, font=f(13, "bold"), command=apply).pack(side="right", padx=(8, 8))
        ctk.CTkButton(foot, text="취소", height=40, width=96, corner_radius=8, fg_color="transparent",
                      hover_color=RAISED, text_color=TEXT, font=f(13), command=w.destroy).pack(side="right")
        # 모달(grab)로 만들지 않는다: 설정 창이 떠 있어도 본 창 STOP 버튼은 눌려야 한다

    def call(self, cli, ok_text, fail_text):
        if not cli.service_is_ready():
            return self.say("제어가 꺼져 있어 요청을 보낼 수 없습니다.", True)
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda fu: self.root.after(
            0, lambda: self.say(ok_text) if fu.result() and fu.result().success else self.say(fail_text, True, 15)))

    def on_stop(self):
        self.keys.put(ord("x"))  # 인식 해제 (인식 노드도 /robot_safety/stop을 부른다)
        self.call(self.stop_cli, "정지했습니다.", "정지가 확인되지 않았습니다. 필요하면 로봇 전원을 끄세요.")

    def on_reset(self):
        self.call(self.reset_cli, "정지를 해제했습니다. 샤카로 다시 시작하세요.",
                  "정지를 해제하지 못했습니다. 팔이 완전히 멈췄는지, 카메라에 손이 보이는지 확인하세요.")

    def on_key(self, e):
        if e.keysym == "space" or e.char == "x":
            self.on_stop()
            return "break"
        if e.char in ("a", "o", "p"):
            self.keys.put(ord(e.char))
            return "break"

    def on_joint(self, msg):
        self.joint_t = time.monotonic()
        self.joint_n += 1
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joints = [pos[j] for j in JOINTS]

    def on_cmd(self, msg):
        if not msg.hold:
            t = msg.target_xyz
            self.target, self.target_t = (t.x, t.y, t.z), time.monotonic()

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
            state = data["state"]
        except (ValueError, TypeError, KeyError):
            return
        fault = data.get("fault")
        reason = FAULT_LABELS.get(str(fault.get("reason")), "정지 원인을 확인하세요") if isinstance(fault, dict) else ""
        if data.get("halt_error"):
            reason += " (제어기 정지 미확인)"
        self.robot = (state, reason)

    # ---------------- 주기 ----------------
    def tick(self):
        self.ex.spin_once(timeout_sec=0)
        joints = time.monotonic() - self.joint_t < 1.0
        connected, readying = alive(self.bringup), alive(self.ready)
        control = alive(self.cmd) and alive(self.bridge)

        if self.bringup is not None and not connected:
            self.bringup = None
            self.say("Gazebo가 꺼졌습니다. 기록: data/sim_logs/gazebo.log" if self.sim else
                     "로봇 연결이 끊겼습니다. 포트와 전원을 확인하세요. 기록: data/real_logs/bringup.log", True, 30)
        if self.ready is not None and not readying:
            self.ready_done = self.ready.returncode == 0
            self.say("준비 자세 완료. 제어 켜기를 누르세요." if self.ready_done
                     else "준비 자세로 가지 못했습니다. 기록: data/real_logs/ready.log", not self.ready_done, 30)
            self.ready = None
        if (self.cmd or self.bridge) and not control:
            stop([self.cmd, self.bridge])
            self.cmd = self.bridge = None
            self.say(f"제어가 멈췄습니다. 기록: {os.path.relpath(LOGS[self.sim], ROOT)}/command.log, bridge.log", True, 30)
        if not control:
            self.robot = None
        if self.hand.error:
            self.say(f"카메라를 열지 못했습니다: {self.hand.error}", True, 60)
            self.hand.error = None

        self.paint_steps(connected, joints, readying, control)
        self.paint_state(control)
        self.paint_readings()
        self.paint_arm(joints)
        if time.monotonic() - self.status_t > 0.5:  # 표시줄은 0.5초마다
            self.status_t = time.monotonic()
            self.paint_statusbar(connected, joints, control)
        if time.monotonic() > self.msg_until:
            self.msg.configure(text=self.hint(connected, joints, control), text_color=MUTED)

        img = self.frame
        if img is not None:
            self.frame = None
            photo = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)))
            self.view_lbl.configure(image=photo)
            self.view_lbl.image = photo  # Tk가 그림을 지우지 않게 참조 유지
        self.root.after(15, self.tick)

    def paint_steps(self, connected, joints, readying, control):
        """단계 버튼: 지금 할 단계는 청보라로 채움, 켜진 단계는 보통 버튼 + 초록 상태등 + 되돌리는 동작 이름
        ("연결 끊기"·"제어 끄기"), 아직 못 하는 단계는 흐리게. 체크 표시는 "상태 표시"로 읽혀서 쓰지 않는다."""
        if self.sim:  # Gazebo는 다시 누르면 끈다(제어가 꺼져 있을 때만)
            first = ("plug", "Gazebo 끄기" if connected else "Gazebo 켜기", not control, connected and joints)
            second = ("arm", "준비 자세 (실물만)", False, False)
        else:
            first = ("plug", "로봇 연결 끊기" if connected else "로봇 연결", not control and not readying,
                     connected and joints)
            second = ("arm", "이동 중" if readying else "준비 자세 다시" if self.ready_done else "준비 자세",
                      joints and not readying and not control, self.ready_done)
        specs = [
            first,
            second,
            ("power", "제어 끄기" if control else "제어 켜기", joints and not readying, control),
        ]
        current = next((i for i, (_, _, enabled, done) in enumerate(specs) if enabled and not done), None)
        if self.sim and connected and not joints:
            current = None  # Gazebo가 뜨는 중: 끄기 버튼을 강조하지 않는다
        for i, (b, (name, text, enabled, done)) in enumerate(zip(self.steps, specs)):
            if i == current:
                look = (ACCENT, "#FFFFFF", ACCENT, ACCENT_HOVER, name)
            elif done:  # 켜져 있음(초록 상태등): 누르면 끈다
                look = (RAISED, TEXT if enabled else MUTED, RAISED, LINE, "dot")
            else:
                look = (SURFACE, TEXT if enabled else MUTED, LINE, RAISED, name)
            key = (text, enabled, look)
            if getattr(b, "_last", None) == key:  # 바뀐 때만 다시 그린다(CTk 위젯은 configure마다 다시 그림)
                continue
            b._last = key
            fg, tc, bc, hover, icon_name = look
            b.configure(text=f" {text}", image=ico(icon_name, RUN if icon_name == "dot" else tc, 20),
                        fg_color=fg, text_color=tc, text_color_disabled=tc, border_color=bc, hover_color=hover,
                        state="normal" if enabled else "disabled")
            b.configure(cursor="hand2" if enabled else "arrow")  # CTk는 리눅스에서 손 모양 커서를 안 바꾼다

    def paint_state(self, control):
        v = self.view or {}
        if not control:
            color, title, sub = None, "제어 꺼짐", "위의 단계를 차례로 진행하세요."
        elif self.robot is None or self.robot[0] == "WAITING_FOR_MODEL":
            color, title, sub = None, "제어 준비 중", "로봇 정보를 받는 중입니다."
        elif self.robot[0] == "STOPPED":
            color, title, sub = STOP, "정지됨", f"{self.robot[1]}\nRESET을 누른 뒤 샤카로 다시 시작하세요."
        elif self.robot[0] == "READY":
            color, title, sub = READY, "조종 대기", "명령 손으로 샤카를 0.5초 하세요."
        else:
            color, title = RUN, MODE_TEXT.get(v.get("mode"), "조종 중")
            sub = f"{SIDE_TEXT.get(v.get('side'), '')}으로 조작 중" if v.get("armed") else ""
            if v.get("note"):
                sub = "두 손이 겹쳤습니다. 손을 떼면 이어집니다."
        key = (color, title, sub)
        if getattr(self, "_slab_last", None) == key:
            return
        self._slab_last = key
        self.slab.configure(fg_color=TINT.get(color, RAISED))
        self.state_lbl.configure(text=title, text_color=color or TEXT)
        self.sub_lbl.configure(text=sub)

    def paint_statusbar(self, connected, joints, control):
        now = time.monotonic()
        if now - self.hz_t >= 1.0:
            self.joint_hz, self.joint_n, self.hz_t = self.joint_n / (now - self.hz_t), 0, now
        dot = lambda c: ico("dot", c, 10)  # noqa: E731
        port = self.port.get().replace("/dev/", "")
        state = self.robot[0] if self.robot else "-"
        scolor = {"RUNNING": RUN, "READY": READY, "STOPPED": STOP}.get(state, MUTED)
        items = {
            "robot": (f"  Gazebo  {'running' if connected else 'off'}" if self.sim else
                      f"  Robot  {'connected ' + port if connected else 'disconnected'}", RUN if connected else MUTED),
            "joints": (f"  Joints  {self.joint_hz:.0f} Hz" if joints else "  Joints  -", RUN if joints else MUTED),
            "control": (f"  Control  {'on' if control else 'off'}", RUN if control else MUTED),
            "bridge": (f"  Bridge  {state}", scolor if control else MUTED),
            "camera": (f"Camera  {preview_ui._fps['v']:.1f} fps" if self.view else "Camera  -", None),
            "filter": (f"Filter  {(self.view or {}).get('filter', '-')}", None),
            "logs": (f"Logs  {os.path.relpath(LOGS[self.sim], ROOT)}", None),
        }
        for key, (text, color) in items.items():
            lbl = self.sb[key]
            if getattr(lbl, "_last", None) != (text, color):
                lbl._last = (text, color)
                lbl.configure(text=text, image=dot(color) if color else None)

    def paint_arm(self, joints):
        now = time.monotonic()
        if now - self.arm_t < 0.1:  # 10Hz면 충분(캔버스를 통째로 다시 그린다)
            return
        self.arm_t = now
        q = self.joints if joints else None
        target = self.target if now - self.target_t < 0.5 else None  # HOLD 중엔 고리를 지운다
        key = (None if q is None else tuple(round(v, 3) for v in q),
               None if target is None else tuple(round(v, 3) for v in target))
        if key != self.arm_last:
            self.arm_last = key
            self.arm.draw(q, target, font=self.arm_font)

    def paint_readings(self):
        v = self.view or {}
        closed = v.get("gripper") == "CLOSE"
        pinch = v.get("pinch")
        self.grip_val.configure(text="Closed" if closed else "Open" if v else "-", text_color=READY if closed else TEXT)
        self.bar(self.grip_bar, 0 if pinch is None else 1 - min(pinch / 0.5, 1.0), READY if closed else RUN)  # 가까울수록 참
        shaka = v.get("shaka", 0.0) or 0.0
        self.grip_num.configure(text="" if pinch is None else f"pinch {pinch:.2f}")
        self.shaka_num.configure(text=f"{shaka * 100:.0f}%" if shaka > 0 else "")
        self.shaka_val.configure(text={"call": "Shaka", "peace": "V sign", "absent": "Not visible"}.get(v.get("gesture"), "Visible" if v.get("gesture") else "-"))
        self.bar(self.shaka_bar, shaka, ACCENT)
        fast = v.get("fast", False)
        if v.get("armed"):
            self.speed_val.configure(text="Too fast" if fast else "OK", text_color=STOP if fast else TEXT)
            self.speed_num.configure(text=f"{v.get('speed', 0):.0f} / {v.get('speed_warn', 180):.0f} px/s")
            self.speed(min(v.get("speed", 0) / (2 * v.get("speed_warn", 180)), 1.0), fast)
        else:
            self.speed_val.configure(text="-", text_color=TEXT)
            self.speed_num.configure(text="")
            self.speed(0, False)

    def speed(self, value, fast):
        key = (round(value, 2), fast)
        if key == self.speed_last:
            return
        self.speed_last = key
        if value < 0.02:
            self.speed_fill.place_forget()
        else:
            self.speed_fill.configure(fg_color=STOP if fast else RUN)
            self.speed_fill.place(x=0, y=0, relwidth=value, relheight=1)
            self.speed_tick.lift()

    @staticmethod
    def bar(bar, value, color):
        # 0이어도 CTkProgressBar는 둥근 점을 그려서, 0일 땐 바탕색으로 숨긴다
        bar.configure(progress_color=color if value > 0.01 else RAISED)
        bar.set(value)

    def hint(self, connected, joints, control):
        if not connected:
            return "Gazebo 켜기를 누르세요." if self.sim else "로봇 USB와 전원을 켜고 1단계를 누르세요."
        if not joints:
            return "Gazebo 관절 신호를 기다리는 중입니다." if self.sim else "로봇 신호를 기다리는 중입니다."
        if not control:
            return "제어를 켜세요." if self.sim else "준비 자세로 옮긴 뒤 제어를 켜세요."
        return "Space 키는 STOP, a 키는 START. RESET은 팔이 멈춘 뒤에만 됩니다."

    def quit(self):
        if alive(self.bringup) and not self.sim and not tk.messagebox.askokcancel(
                "종료", "로봇 연결도 함께 끊습니다. 토크가 꺼지면 팔이 내려앉을 수 있습니다.\n팔을 받칠 준비가 됐나요?"):
            return
        self.shutdown()
        self.root.destroy()

    def shutdown(self):
        self.hand.running = False
        self.hand.join(timeout=3)
        stop([self.ready, self.cmd, self.bridge])
        stop([self.bringup])


def main():
    rclpy.init(args=sys.argv)
    ctk.set_appearance_mode("dark")
    root = ctk.CTk()
    app = App(root)

    def on_signal(*_):  # Ctrl+C·로그아웃: Tk 콜백 안에서 KeyboardInterrupt가 나면 Tk가 삼켜 화면만 멈춰서 직접 받는다
        root.after(0, lambda: (app.shutdown(), root.destroy()))

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        root.mainloop()
    finally:
        app.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
