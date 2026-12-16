#!/usr/bin/env bash
# Standalone measured-motion Gazebo replay. It never starts a PX4 process.
set -euo pipefail
cd "$(dirname "$0")"
folder="$(pwd -P)"
[[ "$folder" == "$HOME"/uav-nav-runtime/fst/gui-*/Display || "$folder" == "$HOME"/uav-nav-runtime/flight-runs/*/Review/Display ]]
test "$HOME" = /home/uav
unit=wia-flight-replay
matches() {
    old="$(systemctl --user show -p WorkingDirectory --value "$1")"
    cmp -s "$old/pairs.json" "$folder/pairs.json" || return 1
    if [[ -f "$old/../Transfer/pairs.json" || -f "$folder/../Transfer/pairs.json" ]];then
        cmp -s "$old/../Transfer/pairs.json" "$folder/../Transfer/pairs.json" || return 1
    fi
    if [[ -f "$old/../Guidance/pairs.json" || -f "$folder/../Guidance/pairs.json" ]];then
        cmp -s "$old/../Guidance/pairs.json" "$folder/../Guidance/pairs.json" || return 1
    fi
    cmp -s "$old/show.py" "$folder/show.py" && cmp -s "$old/paint.cc" "$folder/paint.cc"
}
key="$({ cat pairs.json show.py paint.cc; for extra in ../{Transfer,Guidance}/pairs.json;do if [[ -f "$extra" ]];then cat "$extra";fi;done; } | sha256sum | cut -c1-10)"
for candidate in wia-flight-replay "wia-flight-replay-$key";do
    if systemctl --user is-active --quiet "$candidate";then
        if matches "$candidate";then echo "The same measured flights are open at $old.";exit 0;fi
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
for i in $(seq 1 185);do
    if ! systemctl --user is-active --quiet "$unit";then tail -30 "$log";exit 1;fi
    if grep -qs '^Replay ' "$log";then
        echo "Gazebo shows six recorded PX4 flights per group. Left APF or APF-VG, right PPO."
        echo "Log $log"
        exit 0
    fi
    sleep 1
done
echo "Viewer did not confirm readiness. Inspect $log"; exit 1
