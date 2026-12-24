#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=79
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=design3_ur5_79
case "${1:-status}" in
  start|stop) exec ros2 service call "/cell/$1" std_srvs/srv/Trigger '{}' ;;
  events) exec ros2 topic echo /cell/events std_msgs/msg/String --qos-durability transient_local ;;
  status)
    ros2 node list
    ros2 control list_controllers
    ;;
  *) echo "Usage: $0 start|stop|events|status" >&2; exit 2 ;;
esac
