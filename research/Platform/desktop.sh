#!/usr/bin/env bash
# Offline, display-only Ubuntu guest actions. No PX4 commands.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
folder="$(pwd -P)"
[[ "$HOME" == /home/uav && "$folder" == "$HOME"/uav-nav-runtime/fst/gui-qy-*/Display ]]
grep -qa 'linux,dummy-virt' /sys/firmware/devicetree/base/compatible
sha256sum --check --quiet checksums
/usr/bin/python3 -B play.py --check
review(){
  python3 -B - <<'PY'
from pathlib import Path
import json, math
q=json.loads(Path("pairs.json").read_bytes())
assert q["verified"] and q["profile"]=="qingyun2"
layouts={r["id"]: r for r in q["layouts"]}
flights={(r["layout"],r["method"]):r for r in q["flights"]}
count=9 if q["runs"].get("regression") else 6
assert len(q["layouts"])==len(layouts)==count and len(flights)==len(q["flights"])==2*count
if count==9: assert [v["layout_seed"] for v in q["layouts"][6:]]==[91000,91005,91020]
print("Qingyun-2 / recorded PX4 SITL activity / no flight commands")
print("Layout                   Method  Navigation     Time      Goal gap")
for key,row in layouts.items():
    for method in ("APF","PPO"):
        r=flights[key,method]
        tr=r["trace"]
        assert len(tr)>10 and all(p[-1]=="nav" for p in tr)
        assert abs(tr[-1][0]-r["nav_s"])<.00011
        gap=math.dist(tr[-1][1:3],row["goal"])
        if r["outcome"]=="success":
            assert gap<=.35001 and r["nav_s"]<=24.
        elif r["outcome"]=="timeout":
            assert 24<=r["nav_s"]<=24.3
        else:
            assert r["outcome"]=="collision"
        print(f"{key:24} {method:7} {r['outcome']:11} {r['nav_s']:6.3f} s   {gap:6.3f} m")
print(f"Verified {count} scenes, {2*count} navigation tracks. APF left, retrained PPO right.")
PY
}
case "$1" in
 check) review ;;
 summary) review; read -r -p 'Press Enter to close this summary.' _ || true ;;
 play) review; bash ./run.sh fixed ;;
 orbit) review; bash ./run.sh orbit ;;
 install)
   review
   d="$(xdg-user-dir DESKTOP)"
   [[ -n "$d" && "$d" != "$HOME" && "$d" == "$HOME/"* ]] || d="$HOME/Desktop"
   dir="$d/Qingyun-2 Simulation"
   [[ ! -L "$dir" ]]
   mkdir -p "$dir"
   for option in "01 Check records" "02 Play Gazebo scenes" "03 Inspect Gazebo in 3D";do
     item="$dir/$option.desktop"
     # Respect the original managed launcher path on an existing desktop.
     if [[ "$option" == 02* && -f "$dir/02 Play six Gazebo scenes.desktop" ]];then
       item="$dir/02 Play six Gazebo scenes.desktop"
     fi
     if [[ -e "$item" ]];then grep -q '^X-Qingyun-Replay=true$' "$item" || exit 2;fi
     [[ ! -L "$item" ]]
     mode=summary
     icon=utilities-terminal
     if [[ "$option" == 02* ]];then mode=play;icon=media-playback-start;fi
     if [[ "$option" == 03* ]];then mode=orbit;icon=applications-graphics;fi
     cat > "$item" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=$option
Comment=Qingyun-2 simulation replay only
Exec=/bin/bash "$folder/desktop.sh" $mode
Icon=$icon
Terminal=true
StartupNotify=false
X-Qingyun-Replay=true
EOF
     chmod u+x "$item"
     desktop-file-validate "$item"
     gio set "$item" metadata::trusted true
   done
   echo "Installed three simulation actions under $dir"
   ;;
 *) echo 'Expected install, check, summary, play or orbit.' >&2;exit 2 ;;
esac
