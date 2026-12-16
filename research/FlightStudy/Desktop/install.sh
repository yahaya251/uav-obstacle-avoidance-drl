#!/usr/bin/env bash
set -euo pipefail
base="$HOME/uav-nav-runtime"
d="$(cd "$(dirname "$0")/.." && pwd -P)"
[[ "$HOME" == /home/uav && "$d" == "$base"/fst/gui-* ]]
grep -qa "linux,dummy-virt" /sys/firmware/devicetree/base/compatible
bash "$d/Desktop/session.sh" check
if [[ "$1" == check ]];then exit;fi
case "$1" in install|demo|steps) ;; *) echo 'Use install, demo, steps or check.' >&2; exit 2;; esac
desk="$(xdg-user-dir DESKTOP)"
[[ -n "$desk" && "$desk" != "$HOME" && "$desk" == "$HOME/"* ]] || desk="$HOME/Desktop"
mkdir -p "$desk" "$d/previous" "$base/flight-runs"
if [[ -e "$base/flight-current" && ! -L "$base/flight-current" ]];then echo "Existing user directory preserved.";exit 1;fi
for n in 00 01 02 03 04 05 06 07 08 09 10;do
    f="$desk/wia-final-$n.desktop"
    if [[ -e "$f" || -L "$f" ]];then
        if [[ ! -f "$f" || -L "$f" ]] || ! grep -qx 'X-WIA-Final=true' "$f";then echo "Preserving unmanaged entry $f";exit 1;fi
        cp -p "$f" "$d/previous/"
    fi
done
ln -sfnT "$d" "$base/flight-current"
shortcut() {
  local f="$desk/wia-final-$1.desktop"
  cat > "$f" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=$1 $2
Comment=WIA3002 simulated flights only
Exec=/bin/bash "$base/flight-current/Desktop/launch.sh" $3
Icon=$4
Terminal=true
StartupNotify=false
X-WIA-Final=true
EOF
  chmod u+x "$f"
  desktop-file-validate "$f"
  gio set "$f" metadata::trusted true
}
shortcut 00 'Demo - All Six Scenes' demo media-playback-start
shortcut 01 'Check ROS 2 and PX4 SITL' check utilities-terminal
shortcut 02 'Run One Live Flight' one applications-science
shortcut 03 'Main Test - All Six Scenes' test applications-science
shortcut 04 'Gazebo - Recorded Flight Pairs' replay media-playback-start
shortcut 05 'Isaac and Gazebo Comparison' compare text-html
shortcut 06 'Open Flight Logs' logs folder
shortcut 07 'Full Ubuntu Run and Demo' full applications-science
shortcut 08 'Approach Filter - All Six Scenes' transfer applications-science
shortcut 09 'APF Virtual Goal - All Six Scenes' guidance applications-science
shortcut 10 '3D Flight Review - All Layouts' orbit text-html
echo "Eleven managed shortcuts at $desk"
case "$1" in
 demo) bash "$d/Desktop/session.sh" replay ;;
 steps) sed -n 's/^Name=//p' "$desk"/wia-final-??.desktop ;;
 install) echo "Desktop actions ready." ;;
 *) exit 2 ;;
esac
