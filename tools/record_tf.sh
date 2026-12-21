#!/usr/bin/env bash
# Only for a stationary rig missing both fixed sensor transforms.
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/robotbase_ws_renya/install/setup.bash"
export ROS_DOMAIN_ID=54 ROBOTBASE_TF_PREFIX=robot
urdf="$(ros2 pkg prefix --share robotbase_bringup)/urdf/robotbase.urdf"
params="$(mktemp --suffix=.yaml)"
trap 'rm -f "$params"' EXIT
/usr/bin/python3 - "$urdf" "$params" <<'PY'
from pathlib import Path
import sys, yaml, xml.etree.ElementTree as ET
text=Path(sys.argv[1]).read_text()
xml=ET.fromstring(text)
children={j.find("child").get("link") for j in xml.findall("joint")
          if j.get("type")=="fixed" and j.find("parent").get("link")=="base_footprint"}
if not {"hokuyo_link","lidar_link"} <= children:
    raise SystemExit("URDFの固定リンクを確認できません")
Path(sys.argv[2]).write_text(yaml.safe_dump({"/**":{"ros__parameters":{
    "robot_description":text,"frame_prefix":"robot/","use_sim_time":False}}}))
PY
ros2 run robot_state_publisher robot_state_publisher --ros-args -r __node:=care_capture_state_publisher --params-file "$params"
