#!/usr/bin/env bash
# Desktop shell, independent of any active Python venv.
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=54 ROBOTBASE_TF_PREFIX=robot
umask 077
for py in /usr/bin/python3 "$HOME/venvs/person_search/bin/python"; do
    [ -x "$py" ] || continue
    if "$py" -B -c '
import sys, tkinter, cv2, yaml, shutil
from vision_lab import recorder
from vision_lab.record_sensors import bag
assert shutil.which("fuser"), "fuser (psmisc) required"
assert "sqlite3" in bag.get_registered_writers(), "rosbag2 sqlite3 required"
print(sys.executable, sys.version.split()[0], "OpenCV", cv2.__version__, "C920", recorder.devices())
'; then
        if [ "${CARE_DARK_ROOM:-}" = 1 ]; then
            exec "$py" -B -m vision_lab.dark_gui "$@"
        fi
        if [ "${1:-}" = "--check" ]; then exit 0; fi
        exec "$py" -B -m vision_lab.recorder
    fi
done
echo "Jazzy と録画用依存関係を同時に読み込めません。上記エラーを確認してください。" >&2
exit 1
