#!/bin/bash
# Separate launch wrapper. Does not modify the launcher, route or ROS settings.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RENYA="$HOME/robotbase_ws_renya"
DRIVER="$HOME/roboteq-diagnostic-trial.EZSWdo/ws"
if [ "$#" -ne 1 ]; then
    echo 'BLOCKED: specify the separately reviewed release directory (not the current trial).'
    exit 2
fi
RELEASE="$(realpath "$1")"
test -f "$RELEASE/release.json" || { echo 'BLOCKED: no reviewed release manifest'; exit 2; }
test -t 0 || { echo 'BLOCKED: interactive terminal required'; exit 2; }
test "$(whoami)" = koko-chan-nuc
source /opt/ros/jazzy/setup.bash
source "$RENYA/install/setup.bash"
source "$DRIVER/install/local_setup.bash"
source "$RELEASE/install/local_setup.bash"
export ROS_DOMAIN_ID=54 CARE_PATROL_RENYA_V4=1 ROBOTBASE_TF_PREFIX=robot
# Retain the actual launcher discovery environment; no cross-domain bridging.
exec python3 -B "$HERE/start_review.py" "$RELEASE"
