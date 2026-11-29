#!/usr/bin/env bash
# Copy the message ABI used by this board's USB DDS installation.
set -euo pipefail
board=${X5_SSH:-sunrise@192.168.0.102}
root=${X5_WORK:-$HOME/.cache/openvins-x5}/sysroot/opt/x5-px4-msgs
prefix=$(ssh -o BatchMode=yes "$board" 'source /opt/ros/humble/setup.bash && source ~/uav-usb-dds/install/setup.bash && ros2 pkg prefix px4_msgs')
mkdir -p "$root/include" "$root/lib"
rsync -rLt "$board:$prefix/include/px4_msgs/px4_msgs/" "$root/include/px4_msgs/"
rsync -Lt "$board:$prefix/lib/libpx4_msgs__rosidl_typesupport_cpp.so" "$root/lib/"
