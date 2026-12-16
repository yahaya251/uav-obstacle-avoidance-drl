#!/usr/bin/env bash
# Keep the install running across SSH disconnects, and make failures observable.
set -euo pipefail
[[ $(id -un) == uav && $HOME == /home/uav && $(arch) == aarch64 ]]
grep -qa linux,dummy-virt /sys/firmware/devicetree/base/compatible
[[ $(hostname) == cleanarm && -f /var/lib/flight-seed ]]
cd -- "$(dirname -- "$0")"
log="$HOME/flight-install.log"
ok="$HOME/.flight-install-complete"
unit=flight-provision
running() { systemctl is-active --quiet "$unit"; }
overlay_progress() {
    # Individual ROS generators can run for many minutes before CMake advances.
    local dir="$HOME/.local/share/uav-nav-sim/ros_ws/build/px4_msgs"
    [[ -d "$dir" ]] || return 0
    find "$dir" -ignore_readdir_race -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.o' \) -printf '%f\n' |
        awk '/\.o$/ {objects++; next} {headers++}
             END {printf "ROS px4_msgs has %d headers and %d object files.\n", headers, objects}' || true
}
case "${1:-}" in
    start)
        if running; then
            echo 'Installer is already running.'
        elif [[ -f "$ok" ]]; then
            bash bootstrap.sh check
        else
            sudo -n systemd-run --collect --unit="$unit" --uid=uav --setenv=HOME="$HOME" \
                --setenv=USER=uav --setenv=UAV_BUILD_JOBS=8 --setenv=LANG=C.UTF-8 \
                /bin/bash "$PWD/provision.sh" install
        fi
        ;;
    status|follow)
        if [[ $1 == status ]]; then
            [[ ! -f "$log" ]] || tail -n 12 "$log"
            if running; then
                overlay_progress
                echo 'Installation still running.'
            elif [[ -f "$ok" ]]; then
                echo 'Installation finished.'
            else
                echo 'Installation incomplete. Check ~/flight-install.log.' >&2
                exit 1
            fi
            exit 0
        fi
        next=1
        report_at=0
        if [[ -f "$log" ]]; then
            count=$(wc -l < "$log")
            if (( count > 12 )); then next=$((count-11)); fi
        fi
        while running; do
            if (( SECONDS >= report_at )); then
                overlay_progress
                report_at=$((SECONDS+60))
            fi
            if [[ -f "$log" ]]; then
                count=$(wc -l < "$log")
                if (( count >= next )); then
                    sed -n "${next},${count}p" "$log"
                    next=$((count+1))
                fi
            fi
            sleep 10
        done
        [[ ! -f "$log" ]] || tail -n 12 "$log"
        [[ -f "$ok" ]] || { echo 'Installation incomplete. Check ~/flight-install.log.' >&2; exit 1; }
        echo 'Installation finished.'
        ;;
    install)
        exec >>"$log" 2>&1
        cleanup() {
            local rc=$?
            sudo -n rm -f /etc/apt/apt.conf.d/91-flight-guest
            echo "Installer exited with code $rc on $(date -u)"
        }
        trap cleanup EXIT
        echo "Provisioning started on $(date -u)"
        sudo -n true
        sudo tee /etc/apt/apt.conf.d/91-flight-guest >/dev/null <<'EOF'
Acquire::Retries "3";
Acquire::Languages "none";
Acquire::http::Pipeline-Depth "8";
APT::Install-Recommends "false";
DPkg::Lock::Timeout "3600";
Dpkg::Use-Pty "0";
EOF
        export DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a
        # Network-only source retrieval may run alongside desktop setup. Serialize dpkg.
        bash ../bootstrap-ubuntu.sh fetch >"$HOME/flight-sources.log" 2>&1 &
        fetch=$!
        sudo apt-get update
        bash desktop.sh
        if ! wait "$fetch"; then echo 'Source retrieval incomplete. Retrying during installation.'; fi
        bash bootstrap.sh install
        DISPLAY=:0 XAUTHORITY="$HOME/.Xauthority" xrandr --current | grep 'current 1920 x 1080'
        touch "$ok"
        ;;
    *) echo 'Usage: provision.sh start | status | follow' >&2; exit 2 ;;
esac
