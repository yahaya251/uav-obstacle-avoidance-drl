#!/usr/bin/env bash
set -u

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
action="${1:-}"
if [[ $# -gt 0 ]]; then shift; fi
entrypoint="$script_dir/ubuntu-start.sh"
if [[ ! -r "$entrypoint" ]]; then entrypoint="$script_dir/start.sh"; fi
status=0
pause=1
if [[ "${1:-}" == --no-pause ]]; then
  pause=0
  shift
fi
if [[ $# -ne 0 && "$action" != demo-steps ]]; then
  echo 'Unexpected launcher arguments. Run start.sh help for the supported actions.' >&2
  exit 2
fi

run_managed() (
  graphical=0
  timed=0
  verify_capture=0
  case "$1" in
    start-gui) graphical=1 ;;
    capture) timed=1 ;;
    capture-gui) graphical=1; timed=1; verify_capture=1 ;;
    verified-capture) timed=1; verify_capture=1 ;;
  esac
  if [[ "$graphical" == 1 && -z "${DISPLAY:-}" ]]; then
    printf '%s\n' 'Open this launcher on the Ubuntu graphical desktop with an X11 display.' >&2
    exit 1
  fi
  if existing="$(bash "$entrypoint" active-run)"; then
    printf 'Stop the current simulation before starting another.\n%s\n' "$existing" >&2
    exit 1
  fi
  launch_log="$(mktemp)" || exit 1
  run=''
  started=''
  viewer=''
  check_pid=''
  scan_pid=''
  emitted_run() { sed -n 's@^Starting passive simulation. Logs: @@p' "$launch_log"; }
  stop_managed() {
    local active
    active="$(bash "$entrypoint" active-run)" || return 1
    [[ -n "$run" && "$run" == "$active" ]] || return 1
    bash "$entrypoint" stop
  }
  close_viewer() {
    [[ -n "$viewer" ]] || return 0
    kill -TERM -- "-$viewer" 2>/dev/null || kill -TERM "$viewer" 2>/dev/null || true
    for _ in {1..10}; do
      kill -0 "$viewer" 2>/dev/null || break
      sleep .2
    done
    if kill -0 "$viewer" 2>/dev/null; then kill -KILL -- "-$viewer" 2>/dev/null || true; fi
    wait "$viewer" 2>/dev/null || true
  }
  cleanup() {
    local validator_pid
    for validator_pid in "$check_pid" "$scan_pid"; do
      if [[ -n "$validator_pid" ]]; then
        kill -TERM -- "-$validator_pid" 2>/dev/null || kill -TERM "$validator_pid" 2>/dev/null || true
        wait "$validator_pid" || true
      fi
    done
    if [[ -z "$run" ]]; then run="$(emitted_run)"; fi
    if [[ -n "$started" ]]; then
      if ! stop_managed; then
        kill -TERM -- "-$started" 2>/dev/null || kill -TERM "$started" 2>/dev/null || true
      fi
      wait "$started" || true
    fi
    close_viewer
    if [[ -n "$run" && -d "$run" ]]; then cp -- "$launch_log" "$run/launcher.log"; fi
    rm -f -- "$launch_log" "$launch_log.check" "$launch_log.scan"
  }
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM

  start_args=()
  if [[ "$timed" == 1 ]]; then
    printf '%s\n' 'Starting 45-second capture after readiness.'
    start_args=(--duration 45)
  fi
  setsid bash "$entrypoint" start "${start_args[@]}" > "$launch_log" 2>&1 &
  started=$!
  until grep -q '^Ready:' "$launch_log" || ! kill -0 "$started" 2>/dev/null; do sleep 1; done
  cat "$launch_log"
  run="$(emitted_run)"
  if [[ -z "$run" ]] || ! grep -q '^Ready:' "$launch_log"; then
    printf '%s\n' 'Simulation did not reach readiness.' >&2
    exit 1
  fi
  export UAV_EXPECTED_RUN="$run"
  if [[ "$graphical" == 1 ]]; then
    printf 'Opening Gazebo GUI. Log: %s\n' "$run/gazebo-gui.log"
    setsid bash "$entrypoint" gui > "$run/gazebo-gui.log" 2>&1 &
    viewer=$!
  fi

  result=0
  if [[ "$timed" == 1 ]]; then
    # Both validators need the same live capture, especially on a slow guest.
    setsid bash "$entrypoint" check --record > "$launch_log.check" 2>&1 &
    check_pid=$!
    setsid bash "$entrypoint" scan --record > "$launch_log.scan" 2>&1 &
    scan_pid=$!
    wait "$check_pid" || result=$?
    check_pid=''
    wait "$scan_pid" || result=$?
    scan_pid=''
    cat "$launch_log.check" "$launch_log.scan"
  fi
  if [[ -n "$viewer" ]]; then
    while kill -0 "$started" 2>/dev/null && kill -0 "$viewer" 2>/dev/null; do sleep 1; done
    if ! kill -0 "$viewer" 2>/dev/null; then
      gui_status=0
      wait "$viewer" || gui_status=$?
      viewer=''
      if [[ "$gui_status" != 0 ]]; then
        printf 'Gazebo GUI failed. Log: %s\n' "$run/gazebo-gui.log" >&2
        exit "$gui_status"
      fi
      if [[ "$timed" == 0 ]] && kill -0 "$started" 2>/dev/null; then
        stop_managed || result=$?
      fi
    fi
  fi

  server_status=0
  wait "$started" || server_status=$?
  started=''
  if [[ "$timed" == 0 && "$server_status" == 130 ]]; then server_status=0; fi
  if [[ "$server_status" != 0 ]]; then result="$server_status"; fi
  if [[ "$timed" == 0 ]]; then exit "$result"; fi

  if [[ "$result" == 0 && "$verify_capture" == 1 ]]; then
    bash "$entrypoint" verify "$run" || result=$?
  fi
  if [[ "$result" != 0 || ! -f "$run/monitor/run_summary.json" ]]; then
    printf '%s\n' 'Capture or validation did not complete.' >&2
    tail -n 5 "$launch_log" >&2
    if [[ "$result" == 0 ]]; then result=1; fi
    exit "$result"
  fi
  run_id="${run##*/}"
  if [[ ! "$run_id" =~ ^live-[0-9]{8}T[0-9]{6}\.[0-9]{9}Z$ ]]; then
    printf 'Capture returned an unexpected run ID: %s\n' "$run_id" >&2
    exit 1
  fi
  printf 'Capture completed: %s\n' "$run"
  printf 'UAV_CAPTURE_RUN_ID=%s\n' "$run_id"
)

load_desktop_session() {
  local runtime="/run/user/$UID" key value
  if [[ ! -S "$runtime/bus" ]]; then
    echo 'Sign in to the Ubuntu graphical desktop before launching the demonstration.' >&2
    return 1
  fi
  export XDG_RUNTIME_DIR="$runtime"
  export DBUS_SESSION_BUS_ADDRESS="unix:path=$runtime/bus"
  while IFS='=' read -r key value; do
    case "$key" in
      DISPLAY|XAUTHORITY|WAYLAND_DISPLAY|XDG_CURRENT_DESKTOP|XDG_SESSION_TYPE)
        if [[ -z "${!key:-}" && -n "$value" ]]; then export "$key=$value"; fi
        ;;
    esac
  done < <(systemctl --user show-environment)
  # LightDM can finish logging in before XFCE imports DISPLAY into systemd.
  if [[ -f /var/lib/flight-seed && -S /tmp/.X11-unix/X0 && -r "$HOME/.Xauthority" ]]; then
    export DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
    export XDG_CURRENT_DESKTOP="${XDG_CURRENT_DESKTOP:-XFCE}"
  fi
  if [[ ! "${DISPLAY:-}" =~ ^:[0-9]+(\.[0-9]+)?$ ]] ||
      { command -v xdpyinfo >/dev/null && ! xdpyinfo >/dev/null 2>&1; } ||
      { ! command -v xdpyinfo >/dev/null && command -v xrandr >/dev/null && ! xrandr --current >/dev/null 2>&1; }; then
    echo 'A local Ubuntu graphical session with an X11 display is required.' >&2
    return 1
  fi
}

launch_in_desktop() {
  local key
  local -a environment=()
  for key in DISPLAY XAUTHORITY WAYLAND_DISPLAY XDG_CURRENT_DESKTOP XDG_SESSION_TYPE XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS UAV_RUNTIME_STATE UAV_PROJECT_DIR UAV_SIM_DEPS; do
    if [[ -n "${!key:-}" ]]; then environment+=("--setenv=$key=${!key}"); fi
  done
  # Keep windows independent of the initiating terminal, SSH connection and launcher.
  systemd-run --user --quiet --collect --property=Type=exec --property=ExitType=cgroup \
    "${environment[@]}" "$@"
}

passive_viewer_pid() {
  local pid="$1" run="$2"
  [[ "$pid" =~ ^[0-9]+$ && -O "/proc/$pid" ]] &&
    grep -Fzxq -- "UAV_PASSIVE_VIEWER=$run" "/proc/$pid/environ" 2>/dev/null
}

desktop_window_visible() {
  local kind="$1" run="${2:-}" listing window properties pid
  if command -v xprop >/dev/null; then
    listing="$(xprop -root _NET_CLIENT_LIST 2>/dev/null)" || return 1
    for window in ${listing//,/ }; do
      [[ "$window" =~ ^0x[[:xdigit:]]+$ ]] || continue
      properties="$(xprop -id "$window" _NET_WM_PID _NET_WM_NAME WM_NAME WM_CLASS 2>/dev/null)" || continue
      if [[ "$kind" == dashboard ]]; then
        if [[ "$properties" == *"Live UAV Monitoring"* ]]; then return 0; fi
      elif [[ "$properties" == *Gazebo* && "$properties" =~ _NET_WM_PID[^=]*=[[:space:]]*([0-9]+) ]]; then
        if passive_viewer_pid "${BASH_REMATCH[1]}" "$run"; then return 0; fi
      fi
    done
  elif [[ "$kind" == gazebo ]]; then
    # Minimal XFCE images may have xrandr but no xprop. Match the exact
    # managed process, never a simultaneous recorded-flight Gazebo viewer.
    while read -r pid; do
      if passive_viewer_pid "$pid" "$run"; then
        printf '%s\n' 'Matched the passive viewer process. Install x11-utils to check its window.' >&2
        return 0
      fi
    done < <(pgrep -u "$UID" -f 'gz|ruby')
  fi
  return 1
}

ensure_gazebo_viewer() {
  load_desktop_session || return
  local unit=wia3002-gazebo-desktop.service
  # Guest time can jump days when QEMU synchronizes during cold boot.
  # Use elapsed boot time so that a wall-clock correction cannot expire this wait.
  local run started now
  read -r started _ < /proc/uptime || return 1
  started=${started%%.*}
  if run="$(bash "$entrypoint" active-run)"; then
    if desktop_window_visible gazebo "$run"; then
      printf 'Reusing the running simulator and Gazebo viewer: %s\n' "$run"
      return 0
    fi
    if ! systemctl --user is-active --quiet "$unit"; then
      unit=wia3002-gazebo-viewer.service
      if ! systemctl --user is-active --quiet "$unit"; then
        launch_in_desktop --unit="$unit" --setenv="UAV_EXPECTED_RUN=$run" /bin/bash "$entrypoint" gui || return
      fi
    fi
  elif ! systemctl --user is-active --quiet "$unit"; then
    launch_in_desktop --unit="$unit" /bin/bash "$entrypoint" start-gui || return
  fi

  while read -r now _ < /proc/uptime && (( ${now%%.*} - started < 240 )); do
    if run="$(bash "$entrypoint" active-run)" && desktop_window_visible gazebo "$run"; then
      printf 'Gazebo viewer started. Active run: %s\n' "$run"
      return 0
    fi
    if ! systemctl --user is-active --quiet "$unit"; then break; fi
    sleep 2
  done
  printf 'Gazebo is not ready yet. Inspect: journalctl --user -u %s -n 30\n' "$unit" >&2
  return 1
}

retryable_monitor_snapshot() {
  # Wait only for known startup or freshness failures. Never relax check.py.
  /usr/bin/python3 - "$1" <<'PY'
import json
import math
import sys
from pathlib import Path

msg = Path(sys.argv[1]).read_text().strip()
if msg.startswith("Monitor unavailable:"):
    sys.exit(0)
try:
    status = json.loads(msg)
    errors = status["errors"]
    allowed = {"Observation is not ready.", "Monitor tick is missing or stale."}
    state = status.get("vehicle") or {}
    if state.get("armed") is True or state.get("failsafe") is True:
        sys.exit(1)
    age = state.get("received_age_s")
    if (state.get("armed") is False and state.get("failsafe") is False
            and isinstance(age, (int, float)) and math.isfinite(age) and age > 2):
        allowed.add("A recent disarmed PX4 vehicle state is required.")
    if status.get("passed") is False and isinstance(errors, list) and errors and set(errors) <= allowed:
        sys.exit(0)
except (KeyError, TypeError, ValueError, AttributeError):
    pass
sys.exit(1)
PY
}

record_live_check() (
  check_action="$1"
  check_log="$(mktemp)" || return 1
  trap 'rm -f -- "$check_log"' EXIT
  for attempt in {1..8}; do
    if bash "$entrypoint" "$check_action" --record > "$check_log" 2>&1; then
      cat "$check_log"
      return 0
    else
      status=$?
    fi
    # The QEMU viewer can briefly delay ROS callbacks while the first frame renders.
    # Retry only a cold or stale monitor and retain the usual validation thresholds.
    if [[ "$check_action" != check || "$attempt" -eq 8 ]] ||
        ! retryable_monitor_snapshot "$check_log"; then
      cat "$check_log" >&2
      return "$status"
    fi
    printf 'Waiting for fresh ROS and PX4 data after display startup (%s/7).\n' "$attempt"
    sleep 5
  done
)

live_checks() {
  local check scan result=0 UAV_EXPECTED_RUN
  UAV_EXPECTED_RUN="$(bash "$entrypoint" active-run)" || return 1
  export UAV_EXPECTED_RUN
  record_live_check check & check=$!
  record_live_check scan & scan=$!
  wait "$check" || result=$?
  wait "$scan" || result=$?
  return "$result"
}

audit_capture() {
  local run latest='' candidate
  if ! run="$(bash "$entrypoint" active-run)"; then
    run_managed verified-capture
    return
  fi
  for candidate in "${run%/*}"/live-*; do
    if [[ -f "$candidate/independent_verification.json" && -f "$candidate/monitor/run_summary.json" ]]; then
      latest="$candidate"
    fi
  done
  if [[ -n "$latest" ]]; then
    printf 'Rechecking the latest audited capture while keeping the active simulator open: %s\n' "$latest"
    bash "$entrypoint" verify "$latest"
    return
  fi
  printf 'No saved audited capture was found. Checking current ROS and LiDAR data while keeping Gazebo open.\n'
  live_checks
}

open_demo_window() {
  load_desktop_session || return
  if [[ "$1" == dashboard ]] && ! bash "$entrypoint" active-run >/dev/null; then
    echo 'Start the managed simulator before opening the live dashboard.' >&2
    return 1
  fi
  if [[ "$1" == dashboard ]] && desktop_window_visible dashboard; then
    printf '%s\n' 'Reusing the live UAV dashboard.'
    return 0
  fi
  launch_in_desktop /bin/bash "$entrypoint" "$1" || return
  if [[ "$1" == dashboard ]]; then
    printf 'Requested the UAV Dashboard at http://127.0.0.1:8086/.\n'
  else
    printf 'Requested the UAV results folder.\n'
  fi
}

run_ubuntu_demo() {
  load_desktop_session && bash "$entrypoint" preflight && audit_capture && ensure_gazebo_viewer || return
  local result=0
  live_checks || result=$?
  open_demo_window dashboard || result=$?
  open_demo_window results || result=$?
  return "$result"
}

demo_steps() {
  local choice
  local -a actions=(demo-all preflight audit demo-start check scan demo-viewer demo-dashboard demo-results stop)
  if [[ $# -gt 1 ]]; then
    echo 'Usage: start.sh demo-steps [00-09]' >&2
    return 2
  fi
  if [[ $# -eq 1 ]]; then
    choice="$1"
  else
    printf '%s\n' \
      '00 Run Full Ubuntu Demonstration — run all demonstration stages' \
      '01 Check Ubuntu Dependencies — verify operating system and pinned packages' \
      '02 Verify 45-Second SITL Capture — record and audit telemetry when idle' \
      '03 Start SITL and Gazebo — keep the simulation and viewer running' \
      '04 Check UAV Status and ROS — record current health and graph checks' \
      '05 Verify 360° LiDAR — record the 720-ray scan check' \
      '06 Open or Reuse Gazebo Viewer — show the 3D scene' \
      '07 Open UAV Dashboard — show live metrics in the browser' \
      '08 Open UAV Results — show capture and run folders' \
      '09 Stop UAV Simulator — end the demonstration explicitly'
    [[ -t 0 ]] || return 0
    read -r -p 'Choose a step (00–09), or press Enter to leave: ' choice || return 0
    [[ -n "$choice" ]] || return 0
  fi
  if [[ ! "$choice" =~ ^0?[0-9]$ ]]; then
    echo 'Choose a step number from 00 through 09.' >&2
    return 2
  fi
  bash "$script_dir/desktop-action.sh" "${actions[10#$choice]}" --no-pause
}

case "$action" in
  demo-ready)
    if load_desktop_session; then printf 'Ubuntu desktop ready on %s.\n' "$DISPLAY"; else status=1; fi
    ;;
  demo-steps)
    demo_steps "$@" || status=$?
    ;;
  preflight|start|stop|gui|results)
    bash "$entrypoint" "$action" || status=$?
    ;;
  demo-all)
    run_ubuntu_demo || status=$?
    if [[ "$status" -eq 0 ]]; then printf 'Ubuntu demonstration ready. Gazebo, dashboard and results remain open.\n'; fi
    ;;
  audit)
    audit_capture || status=$?
    ;;
  demo-start|demo-viewer)
    ensure_gazebo_viewer || status=$?
    ;;
  demo-dashboard|demo-results)
    open_demo_window "${action#demo-}" || status=$?
    ;;
  check|scan)
    record_live_check "$action" || status=$?
    ;;
  start-gui|capture|capture-gui)
    run_managed "$action" || status=$?
    ;;
  full-gui)
    if [[ -z "${DISPLAY:-}" ]]; then
      echo 'Open this launcher from the Ubuntu graphical desktop.' >&2
      status=1
    else
      # Start the viewer after the verified capture so its cold start cannot starve sensor checks.
      run_managed verified-capture && run_managed start-gui || status=$?
    fi
    ;;
  dashboard|zh|en)
    bash "$entrypoint" dashboard || status=$?
    ;;
  *)
    echo 'Unknown UAV desktop action.' >&2
    exit 2
    ;;
esac

case "$action:$status" in
  dashboard:0|zh:0|en:0|gui:0|results:0) ;;
  *)
    printf '\nExit status %s\n' "$status"
    if [[ "$pause" -eq 1 && -t 0 ]]; then
      read -r -p 'Press Enter to close. ' _ || true
    fi
    ;;
esac
exit "$status"
