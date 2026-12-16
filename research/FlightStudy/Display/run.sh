#!/usr/bin/env bash
# Standalone measured-motion Gazebo replay. It never starts a PX4 process.
set -euo pipefail
cd "$(dirname "$0")"
folder="$(pwd -P)"
[[ "$folder" == "$HOME"/uav-nav-runtime/fst/gui-*/Display || "$folder" == "$HOME"/uav-nav-runtime/flight-runs/*/Review/Display ]]
test "$HOME" = /home/uav
assets=(pairs.json show.py paint.cc screen.py arena.py)
matches() {
    local asset
    old="$(systemctl --user show -p WorkingDirectory --value "$1")"
    for asset in "${assets[@]}";do
        cmp -s "$old/$asset" "$folder/$asset" || return 1
    done
    for asset in ../Transfer/pairs.json ../Guidance/pairs.json;do
        [[ ! -f "$old/$asset" || -f "$folder/$asset" ]] || return 1
    done
}
wait_for_frames() {
    local unit="$1" log="$2" i
    for ((i=0;i<185;i++));do
        if ! systemctl --user is-active --quiet "$unit";then tail -30 "$log";return 1;fi
        if grep -qs '^Replay ' "$log";then
            echo "Gazebo shows six recorded PX4 flight pairs per group. Left APF or APF-VG, right PPO."
            echo "Log $log"
            return 0
        fi
        sleep 1
    done
    echo "Viewer did not confirm readiness. Inspect $log"; return 1
}
for extra in ../{Transfer,Guidance}/pairs.json;do
    if [[ -f "$extra" ]];then assets+=("$extra");fi
done
key="$(sha256sum "${assets[@]}" | sha256sum | cut -c1-10)"
# Serialize simultaneous launches of the same recording, including desktop double-clicks.
exec 9>"$HOME/uav-nav-runtime/replay-$key.lock"
flock 9
for candidate in wia-flight-replay "wia-flight-replay-$key";do
    if systemctl --user is-active --quiet "$candidate";then
        if matches "$candidate";then
            wait_for_frames "$candidate" "$(<"$old/log.path")"
            echo "The same measured flights are open at $old."
            exit 0
        fi
        echo "The previous Gazebo window stays open at $old."
    fi
done
unit="wia-flight-replay-$key"
test -r pairs.json
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
g++ -std=c++17 -O0 paint.cc -o paint $(pkg-config --cflags --libs gz-transport13 gz-msgs10)
log="$PWD/replay-$(date +%Y%m%d-%H%M%S).log"
printf '%s\n' "$log" > log.path
systemd-run --user --collect --unit="$unit" --property="WorkingDirectory=$PWD" \
   --property="StandardOutput=append:$log" --property="StandardError=append:$log" \
   /usr/bin/python3 -B -u show.py
wait_for_frames "$unit" "$log"
