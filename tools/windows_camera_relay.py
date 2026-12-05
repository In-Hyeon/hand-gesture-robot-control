"""Send Windows webcam frames to the Jazzy hand node without saving video."""

import argparse
import base64
from contextlib import suppress
from pathlib import Path
import shlex
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
RELAY_FPS = 24


def wsl_path(path):
    return subprocess.check_output(
        ["wsl.exe", "-d", "Ubuntu-24.04", "--exec", "wslpath", "-a", str(path)],
        encoding="utf-8",
    ).strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--vision-root", type=Path,
                        help="Folder with the Jazzy .venv-ros and models/hand_landmarker.task")
    parser.add_argument("--domain", type=int, default=188)
    parser.add_argument("--no-preview", action="store_true")
    parser.add_argument("--seconds", type=int, help="Stop the camera after this many seconds")
    args = parser.parse_args()
    if sys.platform != "win32":
        parser.error("Start the relay with Windows Python")
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds must be positive")
    if not (ROOT / "install/setup.bash").is_file():
        parser.error("Build hand_teleop_msgs in the team workspace before starting the relay")

    candidates = [args.vision_root.resolve()] if args.vision_root else [
        ROOT, ROOT.parent / "hand-gesture-robot-control",
    ]
    vision = next((path for path in candidates
                   if (path / ".venv-ros/pyvenv.cfg").is_file()
                   and (path / "models/hand_landmarker.task").is_file()), None)
    if vision is None:
        parser.error("Cannot find the Jazzy vision environment; specify --vision-root")

    import cv2
    from hand_teleop.camera import open_camera

    team_path = wsl_path(ROOT)
    vision_path = wsl_path(vision)
    child_args = [f"{vision_path}/.venv-ros/bin/python", "-B", "-u", "-m", "tools.stdin_hand_camera",
                  "--model", f"{vision_path}/models/hand_landmarker.task", "--fps", str(RELAY_FPS)]
    if args.no_preview:
        child_args.append("--no-preview")
    boot = (f"source /opt/ros/jazzy/setup.bash && source {shlex.quote(team_path + '/install/setup.bash')}"
            f" && export ROS_DOMAIN_ID={args.domain} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
            f" && exec {shlex.join(child_args)}")
    capture = open_camera(args.camera)
    try:
        with subprocess.Popen(
            ["wsl.exe", "-d", "Ubuntu-24.04", "--cd", team_path, "--exec", "bash", "-c", boot],
            stdin=subprocess.PIPE,
        ) as child:
            try:
                deadline = time.monotonic() + args.seconds if args.seconds else float("inf")
                while child.poll() is None and time.monotonic() < deadline:
                    start = time.monotonic()
                    ok, frame = capture.read()
                    if not ok or frame is None:
                        raise OSError("Windows webcam stopped supplying frames")
                    encoded, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
                    if not encoded:
                        raise OSError("Could not encode webcam frame")
                    child.stdin.write(base64.b64encode(jpeg) + b"\n")
                    child.stdin.flush()
                    time.sleep(max(0.0, 1 / RELAY_FPS - (time.monotonic() - start)))
            except (KeyboardInterrupt, BrokenPipeError):
                pass
            finally:
                with suppress(BrokenPipeError):
                    child.stdin.close()
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    child.terminate()
            return child.wait()
    finally:
        capture.release()


if __name__ == "__main__":
    sys.exit(main())
