"""Start or control a supervised short-lift commissioning session."""

from rebot_line_robot.ready_session import main


if __name__ == "__main__":
    raise SystemExit(main(short_lift=True))
