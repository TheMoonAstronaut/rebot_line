"""Run the migrated upstream teleoperation CLI with the action-event tap registered.

This is a hardware control entry point, not a diagnostic. Import/--help does not
connect devices. Site motion approval and reBot Line protection integration remain
separate from the upstream SDK's control behavior.
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from . import recording_leader  # noqa: E402,F401
from lerobot.scripts.lerobot_teleoperate import main  # noqa: E402

if __name__ == '__main__':
    main()
