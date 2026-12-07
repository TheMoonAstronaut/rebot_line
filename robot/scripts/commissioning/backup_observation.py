"""Start or control a supervised backup wrist observation session."""

from rebot_line_robot.ready_session import main


if __name__ == "__main__":
    raise SystemExit(main(observation_trial=True))
