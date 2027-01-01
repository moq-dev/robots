#!/bin/bash
# Shell for bridge containers that need the ROS environment their image's
# entrypoint would otherwise set up.
set -e
if [ -d /opt/livekit/ros/jazzy ]; then
    source /opt/livekit/ros/jazzy/setup.bash
else
    source /opt/ros/jazzy/setup.bash
fi
exec /bin/bash "$@"
