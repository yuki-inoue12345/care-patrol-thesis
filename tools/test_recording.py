"""Keep ROS imports out of the offline Launcher2 test interpreter."""

from pathlib import Path
import subprocess
import sys


def test_jazzy_recorder():
    subprocess.run(
        [
            "bash",
            "-c",
            'source /opt/ros/jazzy/setup.bash && exec "$1" -B -m pytest -q tools/recording_checks.py',
            "recording",
            sys.executable,
        ],
        cwd=Path(__file__).resolve().parents[1],
        check=True,
    )
