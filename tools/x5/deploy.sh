#!/usr/bin/env bash
# Deploy to a NEW user-owned directory, never overwrite a running installation.
set -euo pipefail
board=${X5_SSH:-sunrise@192.168.0.102}; base=${X5_WORK:-$HOME/.cache/openvins-x5}
[[ -x $base/bundle-x5-live/bin/run_subscribe_msckf && -r $base/bundle-x5-live/env.bash ]] || { echo 'Run build.sh first.' >&2; exit 1; }
remote=$(ssh -o BatchMode=yes "$board" 'mkdir -p "$HOME/openvins-releases" && mktemp -d "$HOME/openvins-releases/x5-XXXXXXXX"')
rsync -rltz "$base/bundle-x5-live/" "$board:$remote/"
printf 'Board: %s\nRelease: %s\nUse: source %s/env.bash\n' "$board" "$remote" "$remote"
