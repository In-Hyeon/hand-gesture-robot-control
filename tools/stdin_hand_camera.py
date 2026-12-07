"""Use an anonymous local Windows-to-WSL pipe as the camera source."""

import argparse
import base64
from pathlib import Path
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor

from hand_teleop import ros_node, tracker


class CameraPipeClosed(Exception):
    pass


class PipeCapture:
    def __init__(self, executor, fps):
        self.executor = executor
        self.fps = fps

    def read(self):
        packet = sys.stdin.buffer.readline()
        if not packet:
            raise CameraPipeClosed
        pixels = np.frombuffer(base64.b64decode(packet), dtype=np.uint8)
        frame = cv2.imdecode(pixels, cv2.IMREAD_COLOR)
        # Handle /clock and camera services after the blocking read, before the
        # vision node stamps this frame. Keep callbacks on the camera thread.
        for _ in range(3):
            self.executor.spin_once(timeout_sec=0)
        return frame is not None, frame

    def get(self, key):
        return {
            cv2.CAP_PROP_FRAME_WIDTH: 640,
            cv2.CAP_PROP_FRAME_HEIGHT: 480,
            cv2.CAP_PROP_FPS: self.fps,
        }.get(key, 0)

    def release(self):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--fps", required=True, type=int)
    parser.add_argument("--no-preview", action="store_true")
    args = parser.parse_args()
    if not args.model.is_file():
        parser.error("HandLandmarker model is missing")

    tracker.MODEL = args.model
    preview = "false" if args.no_preview else "true"
    # Keep HOLD across short missed detections on the Windows camera relay.
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true",
                     "-p", "mode_when_tracking:=move", "-p", f"preview:={preview}",
                     "-p", "grace_frames:=6", "-p", "grace_s:=0.3"])
    executor = SingleThreadedExecutor()
    ros_node.open_camera = lambda *_camera_settings: PipeCapture(executor, args.fps)
    node = ros_node.HandStateNode()
    executor.add_node(node)
    try:
        print("Camera pipe ready", flush=True)
        while rclpy.ok():
            node.step()
    except (CameraPipeClosed, KeyboardInterrupt):
        pass
    finally:
        executor.shutdown()
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
