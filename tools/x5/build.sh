#!/usr/bin/env bash
set -euo pipefail
dir=$(cd "$(dirname "$0")" && pwd); base=${X5_WORK:-$HOME/.cache/openvins-x5}
export X5_SYSROOT=$base/sysroot
[[ -f $X5_SYSROOT/usr/include/ceres/ceres.h ]] || { echo 'Run prepare.sh first.' >&2; exit 1; }
cmake -S "$dir" -B "$base/build" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$dir/toolchain.cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build "$base/build" --parallel "${JOBS:-3}"
out=$base/bundle-x5-live; mkdir -p "$out"/{bin,lib,config}
install -m755 "$base/build/run_subscribe_msckf" "$out/bin/"
cp -L "$X5_SYSROOT/usr/lib/libceres.so.2" "$out/lib/libceres.so.2"
rsync -rt "$dir/../../config/x5_fc_rt/" "$out/config/x5_fc_rt/"
file "$out/bin/run_subscribe_msckf"
printf 'Deployable directory: %s\n' "$out"
# Minimal relocatable ament index so ROS tooling can find the executable and launch files.
mkdir -p "$out/share/ament_index/resource_index/packages" "$out/share/ov_msckf" "$out/lib/ov_msckf" "$out/licenses"
: > "$out/share/ament_index/resource_index/packages/ov_msckf"
ln -sfn ../../bin/run_subscribe_msckf "$out/lib/ov_msckf/run_subscribe_msckf"
ln -sfn ../../config "$out/share/ov_msckf/config"
cp "$dir/../../ov_msckf/package.xml" "$out/share/ov_msckf/"
rsync -rt "$dir/../../ov_msckf/launch/" "$out/share/ov_msckf/launch/"
cp "$dir/../../LICENSE" "$out/licenses/OpenVINS"; cp "$X5_SYSROOT/usr/share/doc/libceres2/copyright" "$out/licenses/Ceres"
install -m644 "$dir/env.bash" "$out/env.bash"
# Board entry points for the optional ordered stereo bench release.
install -m755 "$dir/realtime/"{run-live,start-bench,record-shake} "$out/"
install -m644 "$dir/realtime/record_shake.py" "$out/"
install -m644 "$dir/realtime/"{check_stereo.py,x5-live-path.rviz,x5-dds.xml} "$out/"
install -m644 "$dir/FOREGROUND.md" "$out/FOREGROUND.md"
