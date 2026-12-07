"""Verify automatic backup observation on hardware without starting a grasp."""

from rebot_line_robot.ready_session import main


if __name__ == "__main__":
    raise SystemExit(main(capture_only=True))
