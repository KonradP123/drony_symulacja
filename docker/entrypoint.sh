#!/bin/bash
# Sources the lab's packages, builds the students' workspace and runs the command.
set -e
mkdir -p "$HOME"
source /opt/ros/jazzy/setup.bash
source /opt/cf_lab_ws/install/setup.bash
if [ -d /lab/student_ws/src ] && [ -z "$CF_SKIP_BUILD" ]; then
  (cd /lab/student_ws && colcon build --symlink-install --event-handlers console_cohesion- \
    > /tmp/colcon.log 2>&1) || { cat /tmp/colcon.log; echo "Your workspace does not build."; exit 1; }
  source /lab/student_ws/install/setup.bash
fi
exec "$@"
