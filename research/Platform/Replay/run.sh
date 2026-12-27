#!/usr/bin/env bash
# A new invocation of the same mode checks for an advancing window first.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
folder="$(pwd -P)"
[[ "$HOME" == /home/uav && "$folder" =~ ^/home/uav/uav-nav-runtime/fst/gui-qy-[a-f0-9]{10}/Display$ ]]
grep -qa linux,dummy-virt /sys/firmware/devicetree/base/compatible
sha256sum --check --quiet checksums
view="${1:-fixed}"
case "$view" in
  fixed) echo "Gazebo top view. Pink APF, cyan PPO, green target. Times refer to recorded navigation." ;;
  orbit) echo "Gazebo 3D inspection. Rendering can be slow on ARM software graphics." ;;
  *) echo "Expected fixed or orbit." >&2; exit 2 ;;
esac
/usr/bin/python3 -B play.py --check
key="$(sha256sum checksums | cut -c1-16)"
unit="wia-qingyun-$view-$key"
exec 9>"$HOME/uav-nav-runtime/$unit.lock"
flock 9

wait_for_frames() {
    local dir="$1" limit="$2" i trace first="" current
    trace="$dir/visible.json"
    for ((i=0;i<limit;i++));do
        if ! systemctl --user is-active --quiet "$unit";then
            tail -n 25 "$dir/replay.log" >&2
            return 1
        fi
        if [[ -s "$trace" ]];then
            current="$(sha256sum "$trace" | cut -d ' ' -f1)"
            if [[ -n "$first" && "$first" != "$current" ]];then
                echo "Gazebo confirmed changing positions or timestamps. Current playback at $dir"
                return 0
            fi
            first="$current"
        fi
        sleep 1
    done
    echo "No changing display state. Check $dir/replay.log and restore the view if minimized." >&2
    return 1
}

if systemctl --user is-active --quiet "$unit";then
    previous="$(systemctl --user show -p WorkingDirectory --value "$unit")"
    [[ "$previous" =~ ^/home/uav/uav-nav-runtime/fst/gui-qy-[a-f0-9]{10}/Display/play-[a-z]+-[[:alnum:]]+$ ]]
    cmp -s checksums "$previous/../checksums"
    # Ask only the matching Gazebo client to restore its own window.
    touch -- "$previous/raise.request"
    wait_for_frames "$previous" 90
    exit
fi

# Keep each view's state separate, including when the second view is launched
# from the same desktop folder. Reuse a local build only for unchanged sources.
exec 8>"$folder/compile.lock"
flock 8
if [[ ! -f libQingyunReplay.so || ! -f library.sha256 ]] || ! sha256sum --check --quiet library.sha256; then
    echo "Building the local display plugin. The first build may take a few minutes."
    bash build.sh
    sha256sum checksums libQingyunReplay.so > library.sha256
fi
flock -u 8
out="$(mktemp -d "$folder/play-$view-XXXXXXXX")"
cp -- libQingyunReplay.so pairs.json play.py arena.py screen.py "$out/"
printf '%s\n' "$out" > "$view.path"
systemd-run --user --collect --unit="$unit" --property="WorkingDirectory=$out" \
   --property=UMask=0077 --property="StandardOutput=append:$out/replay.log" \
   --property="StandardError=append:$out/replay.log" --setenv="WIA_REPLAY_VIEW=$view" \
   /usr/bin/python3 -B -u play.py
wait_for_frames "$out" 220
