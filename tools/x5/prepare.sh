#!/usr/bin/env bash
# Read-only access to the target. Local artifacts live outside the git checkout.
set -euo pipefail
board=${X5_SSH:-sunrise@192.168.0.102}
base=${X5_WORK:-$HOME/.cache/openvins-x5}; root=$base/sysroot
mkdir -p "$root" "$base/debs"
probe=$(ssh -o BatchMode=yes "$board" '. /etc/os-release; printf "%s %s\n" "$VERSION_CODENAME" "$(dpkg --print-architecture)"; test -d /opt/ros/humble/include && test -d /usr/lib/gcc/aarch64-linux-gnu/11')
[[ $probe == 'jammy arm64' ]] || { echo "Unsupported board: $probe" >&2; exit 1; }
for d in usr/include usr/lib/gcc/aarch64-linux-gnu/11 opt/ros/humble/include opt/ros/humble/lib; do
  mkdir -p "$root/$d"; rsync -rltz --safe-links "$board:/$d/" "$root/$d/"
done
d=usr/lib/aarch64-linux-gnu; mkdir -p "$root/$d"
rsync -rltz --links --include='*.so*' --include='*.o' --include='lib*_nonshared.a' --include='libpthread.a' --exclude='*' "$board:/$d/" "$root/$d/"
ln -sfn usr/lib "$root/lib"
ln -sfn ../../../aarch64-linux-gnu/libstdc++.so.6 "$root/usr/lib/gcc/aarch64-linux-gnu/11/libstdc++.so"
ln -sfn aarch64-linux-gnu/ld-linux-aarch64.so.1 "$root/usr/lib/ld-linux-aarch64.so.1"
python3 "$(dirname "$0")/fix-links.py" "$root"
# Match the board's apt metadata. Do not install anything on the board.
meta=$(ssh -o BatchMode=yes "$board" 'apt-get --print-uris download libceres-dev libceres2')
while read -r uri name _size hash; do
  [[ $hash == SHA512:* && $name == *_arm64.deb ]] || { echo "Unexpected apt metadata: $name $hash" >&2; exit 1; }
  url=${uri//\'/}; url=${url/http:/https:}; deb=$base/debs/$name
  if ! printf '%s  %s\n' "${hash#SHA512:}" "$deb" | sha512sum --check --status 2>/dev/null; then
    curl -fL --retry 2 "${X5_PORTS_MIRROR:-https://ports.ubuntu.com}/${url#*://*/}" -o "$deb"
  fi
  printf '%s  %s\n' "${hash#SHA512:}" "$deb" | sha512sum --check --status
  dpkg-deb -x "$deb" "$root"
done <<< "$meta"

"$(dirname "$0")/prepare-px4.sh"
