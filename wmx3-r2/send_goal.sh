#!/bin/bash
# Usage: ./send_goal.sh <start> <middle> <end>     (source env.sh first; joint1 in radians, 4 seconds; Ctrl+C cancels)
# The start has to be the current position of joint1.
set -euo pipefail
[ $# = 3 ] || { sed -n 2,3p "$0" >&2; exit 2; }
point() { echo "{positions: [$1, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: $2}}"; }
exec ros2 action send_goal /movensys_manipulator_arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5, joint6], points: [$(point "$1" 0), $(point "$2" 2), $(point "$3" 4)]}}"
