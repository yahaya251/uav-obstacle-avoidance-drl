#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd -P)"
base="$HOME/uav-nav-runtime"
[[ "$HOME" == /home/uav && "$here" == "$base"/fst/gui-* ]]
grep -qa 'linux,dummy-virt' /sys/firmware/devicetree/base/compatible
export PATH="$base/python/bin:$PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
check() {
    test -r "$HOME/uav_project/ros2_ws/install/setup.bash"
    test -x "$HOME/uav_project/src/PX4-Autopilot/build/px4_sitl_default/bin/px4"
    test -x "$HOME/uav_project/install/xrce/bin/MicroXRCEAgent"
    command -v gz >/dev/null
    command -v g++ >/dev/null
    pkg-config --exists gz-transport13 gz-msgs10 gz-sim8 gz-plugin2
    (set +u
     source /opt/ros/jazzy/setup.bash
     source "$HOME/uav_project/ros2_ws/install/setup.bash"
     python3 -B -c "import rclpy, px4_msgs.msg, gz.sim8, gz.math7, pymavlink, pyulog;print('ROS 2, PX4 bindings, ULog and Gazebo libraries found.')")
    (cd "$here/Sim"; python3 -B -c 'import frozen,controller; assert len(frozen.load_layouts())==6;controller.actor();print("Six layouts. Actor file verified.")')
    (cd "$here/Tools";python3 -B -c 'import audit,publish,gi,cairo; assert len(audit.BANK)==6; print("Flight audit and desktop reader ready.")')
    echo "Available CPU threads: $(nproc --all)"
    free -h|head -2
}
acquire() {
    local out kind rc
    kind="$1"
    out="$run/$kind"
    mkdir "$out"
    for p in "$here"/Sim/*;do
        # The presence of approach.py identifies a distinct measurement protocol.
        if [[ "$kind" == registered && "$p" == */approach.py ]];then continue;fi
        if [[ -f "$p" ]];then cp -p "$p" "$out/";fi
    done
    cd "$out"
    echo "New flight directory $out"
    python3 -B - "$kind" "$choice" "$here" <<'PY'
import json,sys
from pathlib import Path
keys=["open-50000","single_obstacle-50001","corridor-50003","staggered-50012","u_trap-50004","u_trap-50009"]
jobs=[k+"+"+m for k in keys for m in ("APF","PPO")]+[k+"+PPO-v1" for k in keys[-2:]]
if sys.argv[1]=="transfer":
    fb=Path("feedback.py")
    original=fb.read_bytes()
    assert original.count(b"from controller import Tracker")==1
    fb.write_bytes(original.replace(b"from controller import Tracker",b"from approach import Tracker"))
n=int(sys.argv[2])
if sys.argv[1]=="guidance":
    import shutil
    src=Path(sys.argv[3])/"Guidance"
    sys.path.insert(0,str(src))
    import prepare
    shutil.copyfile(src/"detour.py","detour.py")
    for name,content in prepare.inputs().items():Path(name).write_bytes(content)
    jobs=[k+"+APF-VG" for k in keys]
    if n:jobs=[jobs[n-29]]
elif n:jobs=[jobs[(n-1)%14]]
Path("jobs.json").write_text(json.dumps(jobs))
PY
    tar czf input.tar.gz *.json *.py *.sh *.xml *.cc
    systemd-run --user --collect --property="WorkingDirectory=$out" /usr/bin/python3 -B "$here/Display/monitor.py" "$here/Tools/feed.py"
    rc=0
    python3 -B -u batch.py | tee run.log || rc=$?
    if (( rc!=0 && rc!=2 ));then echo "Acquisition stopped. See $out/run.log";return "$rc";fi
    # The Python reader checks every job. A failed landing after a measured impact
    # must meet the full diagnostic tests before it can count as a failed flight.
    python3 -B -u "$here/Desktop/readback.py" | tee verification.log
    echo "Review the results in $out. The reference study has not changed."
}
measured() {
    check
    exec 8>"$base/wia-flight-batch.lock"
    if ! flock -n 8;then echo "Another project batch is active.";exit 2;fi
    if ! flock -n "$base/wia-sitl.lock" true;then echo "Another SITL flight is active.";exit 2;fi
    choice=0
    if [[ "$1" == one ]];then
        printf '%-21s %15s %17s\n' 'Layout' 'Main APF / PPO' 'Limited APF / PPO'
        for line in 'Open 50000|1 / 2|15 / 16' 'Single 50001|3 / 4|17 / 18' 'Corridor 50003|5 / 6|19 / 20' 'Staggered 50012|7 / 8|21 / 22' 'U A 50004|9 / 10|23 / 24' 'U B 50009|11 / 12|25 / 26' 'Prior PPO U A / U B|13 / 14|27 / 28';do
            IFS='|' read -r a b c <<< "$line"
            printf '%-21s %15s %17s\n' "$a" "$b" "$c"
        done
        echo '29-34   APF-VG in the same six layouts, from open space to U B'
        read -rp 'Choose one flight [1-34]: ' choice
        if [[ ! "$choice" =~ ^([1-9]|1[0-9]|2[0-9]|3[0-4])$ ]];then echo 'Choose a number from 1 to 34.';exit 2;fi
    fi
    if [[ "$1" == guidance ]];then
        python3 -B "$here/Desktop/readback.py" --find-transfer
    fi
    run="$(mktemp -d "$base/flight-runs/$(date +%Y%m%d-%H%M%S)-XXXX")"
    if [[ "$1" == guidance ]] || (( choice>28 ));then
        acquire guidance
    elif [[ "$1" == transfer ]] || (( choice>14 ));then
        acquire transfer
    else
        acquire registered
        if [[ "$1" == full ]];then acquire transfer;acquire guidance;fi
    fi
    flock -u 8
    exec 8>&-
    if [[ "$1" == one ]];then xdg-open "$PWD/Flight-3D.html";return;fi
    review="$run/Review"
    if [[ "$1" == transfer ]];then review="$review/Transfer";fi
    if [[ "$1" == guidance ]];then review="$review/Guidance";fi
    xdg-open "$review/Compare.html"
    if [[ "$1" == full ]];then
        (cd "$here/Tools"; python3 -B -c 'from pathlib import Path; import sys,orbit; orbit.make(Path(sys.argv[1]))' "$review")
        mkdir "$review/Display"
        cp -p "$here"/Display/{paint.cc,show.py,screen.py,arena.py,run.sh} "$review/Display/"
        cp -p "$review/pairs.json" "$review/Display/"
        bash "$review/Display/run.sh"
    fi
}
case "$1" in
 check) check ;;
 one|test|transfer|guidance|full) measured "$1" ;;
 replay) bash "$here/Display/run.sh" ;;
 orbit) xdg-open "$here/Flight-3D.html" ;;
 compare) xdg-open "$here/Compare.html" ;;
 logs) xdg-open "$base/flight-runs" ;;
 demo)
    check
    xdg-open "$here/Compare.html"
    if [[ -f "$here/Guidance/Compare.html" ]];then xdg-open "$here/Guidance/Compare.html";fi
    bash "$here/Display/run.sh"
    ;;
 *) echo 'Choose demo, check, one, test, replay, compare, logs, full, transfer, guidance or orbit.' >&2;exit 2;;
esac
