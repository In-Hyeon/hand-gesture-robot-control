"""Expose the bridge's shared safety modules when running from a checkout."""

from pathlib import Path

__path__.append(str(Path(__file__).resolve().parents[1] / "hand_to_robot" / "hand_teleop"))
