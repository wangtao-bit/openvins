# Source this on the board (bash), not the host.
if [[ ${ROS_DISTRO:-} != humble ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash || return 1
fi
source "$HOME/uav-usb-dds/install/local_setup.bash" || return 1
_x5_prefix=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export AMENT_PREFIX_PATH="$_x5_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
unset _x5_prefix
