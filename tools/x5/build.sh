#!/usr/bin/env bash
# Build and assemble an independent ROS 2 prefix on the host.
set -euo pipefail
dir=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$dir/../.." && pwd)
base=${X5_WORK:-$HOME/.cache/openvins-x5}
export X5_SYSROOT=$base/sysroot
[[ -f $X5_SYSROOT/usr/include/ceres/ceres.h ]] || { echo 'Run prepare.sh first.' >&2; exit 1; }
base=$(cd "$base" && pwd)
export X5_SYSROOT=$base/sysroot
cmake -S "$dir" -B "$base/build" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$dir/toolchain.cmake" -DXINGJI_SYSROOT="$X5_SYSROOT" -DCMAKE_BUILD_TYPE=Release
cmake --build "$base/build" --parallel "${JOBS:-3}"

out=$base/bundle-x5-live
pkg=xingji_vio
share=$out/share/$pkg
index=$out/share/ament_index/resource_index/packages
mkdir -p "$share/launch" "$index" "$out"/{bin,lib,config,licenses} "$out/lib/$pkg"
install -m755 "$base/build/xingji_node" "$out/bin/"
cp -L "$X5_SYSROOT/usr/lib/libceres.so.2" "$out/lib/libceres.so.2"
rsync -rt "$repo/config/x5_fc_rt/" "$out/config/x5_fc_rt/"
install -m644 "$repo/apps/ros2/package.xml" "$share/"
rsync -rt --exclude __pycache__ "$repo/apps/ros2/launch/" "$share/launch/"
: > "$index/$pkg"
ln -sfn ../../bin/xingji_node "$out/lib/$pkg/xingji_node"
ln -sfn ../../config "$share/config"

# Keep existing board launchers usable with the new binary. Preserve the
# old namespace in the compatibility launch, including its rviz topics.
legacy=ov_msckf
mkdir -p "$out/share/$legacy/launch" "$out/lib/$legacy"
: > "$index/$legacy"
ln -sfn xingji_node "$out/bin/run_subscribe_msckf"
ln -sfn ../../bin/xingji_node "$out/lib/$legacy/run_subscribe_msckf"
ln -sfn ../../config "$out/share/$legacy/config"
sed 's|<name>xingji_vio</name>|<name>ov_msckf</name>|' "$share/package.xml" > "$out/share/$legacy/package.xml"
sed -e "s/'namespace': 'xingji'/'namespace': 'ov_msckf'/" -e "s/'enabled'/'ov_enable'/g" \
    "$share/launch/stereo.launch.py" > "$out/share/$legacy/launch/subscribe.launch.py"
sed 's|/xingji/|/ov_msckf/|g' "$share/launch/display_ros2.rviz" > "$out/share/$legacy/launch/display_ros2.rviz"

install -m644 "$repo/LICENSE" "$repo/NOTICE.md" "$out/licenses/"
cp "$X5_SYSROOT/usr/share/doc/libceres2/copyright" "$out/licenses/Ceres"
install -m644 "$dir/env.bash" "$out/"
install -m755 "$dir/realtime/"{run-live,start-bench,record-shake} "$out/"
install -m644 "$dir/realtime/"{record_shake.py,check_stereo.py,x5-live-path.rviz,x5-dds.xml} "$out/"
install -m644 "$dir/FOREGROUND.md" "$out/"
file "$out/bin/xingji_node"
printf 'Deployable directory: %s\n' "$out"
