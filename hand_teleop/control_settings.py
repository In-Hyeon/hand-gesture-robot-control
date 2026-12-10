"""통합 조작 창의 설정 화면: 실물에서 자주 바꾸는 파라미터를 슬라이더로 조정한다.

- 기본값 = 지금 저장소에 적용된 값: 명령 노드는 hand_to_robot/config/params.yaml, 모터 게인은
  omx_ai_bringup.launch.py의 arm_p/arm_i/arm_d 기본값. "기본값으로"는 이 값으로 되돌린다.
- "저장"한 값은 기본값과 따로 data/control_settings.json(git 제외)에 두고 다음 실행 때 불러온다.
  기본값(params.yaml·launch)은 고치지 않는다. "적용"만 하면 이 창이 켜져 있는 동안만 쓴다.
- 명령 노드 값은 다음에 제어를 켤 때,
  모터 게인은 다음에 로봇을 연결할 때 -p / 인자로 넘긴다(노드가 시작할 때만 파라미터를 읽어서).
- 카메라(cam)는 인식 노드를 다시 만들어 바로 바꾼다(제어가 꺼져 있을 때만). 기본값은 실행 인자 -p cam:=N(없으면 0).
- 가장자리 띠 폭(edge_band)은 인식 노드 미리보기에도 같은 값이 있어 여기서 바꾸지 않는다.
"""
import glob
import json
import os
import re

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARAMS_YAML = os.path.join(ROOT, "hand_to_robot", "config", "params.yaml")
LAUNCH = os.path.join(ROOT, "hand_to_robot", "launch", "omx_ai_bringup.launch.py")
SAVED = os.path.join(ROOT, "data", "control_settings.json")

# (키, 이름, 단위, 최소, 최대, 간격, 설명). 범위는 실물에서 안전하게 쓸 수 있는 폭으로 좁혀 둔다
MOTION = [
    ("max_speed", "Max speed", "m/s", 0.02, 0.25, 0.01, "손을 따라가는 말단 최고 속도"),
    ("edge_speed", "Edge speed", "m/s", 0.0, 0.25, 0.01, "가장자리 띠 끝에서의 속도, 0이면 가장자리 이동 끔"),
    ("gain_xy", "Gain XY", "", 0.1, 1.0, 0.05, "손 이동량 대비 로봇 평면 이동 배율"),
    ("gain_z", "Gain Z", "", 0.1, 1.0, 0.05, "높이 모드에서 손 이동량 대비 높이 배율"),
    # 브리지가 0.72 rad를 넘는 명령을 정지시키므로 그 아래로만
    ("max_joint_lead", "Joint lead", "rad", 0.1, 0.7, 0.05, "관절 명령이 실제 팔보다 앞설 수 있는 폭"),
    ("gripper_lock_s", "Gripper lock", "s", 0.2, 1.5, 0.1, "그리퍼를 바꾸는 동안 위치를 고정하는 시간"),
]
GAINS = [
    ("arm_p", "Position P", "", 100, 2000, 50, "관절 1~3 위치 P 게인 (ROBOTIS 1000)"),
    ("arm_i", "Position I", "", 0, 2000, 50, "관절 1~3 위치 I 게인 (ROBOTIS 0)"),
    ("arm_d", "Position D", "", 0, 2000, 50, "관절 1~3 위치 D 게인 (ROBOTIS 1000)"),
]


def cameras() -> list:
    """(번호, 이름) 영상 장치. 한 카메라가 video 노드를 여러 개 만들어서(메타데이터용) index 0인 것만."""
    out = []
    for d in sorted(glob.glob("/sys/class/video4linux/video*"), key=lambda d: int(d.rsplit("video", 1)[1])):
        try:
            if open(os.path.join(d, "index")).read().strip() != "0":
                continue
            name = open(os.path.join(d, "name")).read().strip().split(": ")[-1]
        except OSError:
            continue
        out.append((int(d.rsplit("video", 1)[1]), name))
    return out


def load_defaults(cam: int = 0) -> dict:
    """params.yaml의 명령 노드 값 + launch 파일의 게인 기본값 + 카메라(실행 인자)."""
    with open(PARAMS_YAML) as f:
        cmd = yaml.safe_load(f)["command_node"]["ros__parameters"]
    out = {k: float(cmd[k]) for k, *_ in MOTION}
    src = open(LAUNCH).read()
    for k, *_ in GAINS:
        m = re.search(rf"DeclareLaunchArgument\('{k}', default_value='(\d+)'", src)
        if m is None:
            raise ValueError(f"{k} default not found in {LAUNCH}")
        out[k] = int(m.group(1))
    out["cam"] = cam
    return out


def load_saved(defaults: dict, path: str = SAVED) -> tuple:
    """저장한 값 → (값, 안내 문장). 파일이 없으면 기본값. 손으로 고친 파일도 믿지 않는다:
    모르는 키는 버리고, 범위 밖은 범위 안으로, 읽을 수 없으면 기본값."""
    if not os.path.exists(path):
        return dict(defaults), None
    try:
        with open(path) as f:
            raw = json.load(f)
        if not isinstance(raw, dict):
            raise ValueError("not an object")
    except (OSError, ValueError) as exc:
        return dict(defaults), f"저장한 설정을 읽지 못해 기본값을 씁니다({exc})."
    out = dict(defaults)
    for k, _, _, lo, hi, *_ in MOTION + GAINS:
        v = raw.get(k)
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            v = min(max(float(v), lo), hi)
            out[k] = int(round(v)) if k.startswith("arm_") else v
    cam = raw.get("cam")
    if isinstance(cam, int) and not isinstance(cam, bool) and 0 <= cam < 64:
        out["cam"] = cam
    return out, "저장한 설정을 불러왔습니다."


def save(values: dict, path: str = SAVED):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump({k: values[k] for k in [k for k, *_ in MOTION + GAINS] + ["cam"]}, f, indent=2)
    os.replace(tmp, path)  # 쓰다가 꺼져도 이전 파일이 깨지지 않게


def ros_args(values: dict) -> list:
    """명령 노드 -p 인자. double 파라미터라 정수처럼 보여도 소수점을 붙인다(1 → 1.000, 아니면 타입 오류)."""
    out = []
    for k, *_ in MOTION:
        out += ["-p", f"{k}:={values[k]:.3f}"]
    return out


def launch_args(values: dict) -> list:
    return [f"{k}:={int(values[k])}" for k, *_ in GAINS]


if __name__ == "__main__":  # 자체 점검: python -m hand_teleop.control_settings
    d = load_defaults()
    assert set(d) == {k for k, *_ in MOTION + GAINS} | {"cam"}, d
    for k, _, _, lo, hi, *_ in MOTION + GAINS:
        assert lo <= d[k] <= hi, (k, d[k], lo, hi)  # 지금 기본값이 슬라이더 범위 안
    assert ros_args({**d, "gain_xy": 1})[5] == "gain_xy:=1.000"
    import tempfile
    with tempfile.TemporaryDirectory() as t:
        p = os.path.join(t, "s.json")
        assert load_saved(d, p) == (d, None)                       # 파일 없음 → 기본값
        save({**d, "max_speed": 0.2, "arm_p": 900, "cam": 4}, p)
        v, _ = load_saved(d, p)
        assert v["max_speed"] == 0.2 and v["arm_p"] == 900 and v["gain_z"] == d["gain_z"] and v["cam"] == 4
        with open(p, "w") as f:
            json.dump({"max_speed": 9, "arm_i": "x", "bogus": 1, "cam": -1}, f)  # 범위 밖·타입 틀림·모르는 키
        v, _ = load_saved(d, p)
        assert v["max_speed"] == 0.25 and v["arm_i"] == d["arm_i"] and "bogus" not in v and v["cam"] == d["cam"]
        open(p, "w").write("{broken")
        v, note = load_saved(d, p)
        assert v == d and "읽지 못해" in note
    print("control_settings self-check OK:", d, cameras())
