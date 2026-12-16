#!/bin/bash
# Exercise the Mac launcher's control flow without an installed VM or simulator.
set -euo pipefail
dir="$(cd -- "$(dirname -- "$0")" && pwd -P)"
fixture=live-20260102T030405.000000001Z

if [[ ${1:-} == --test-child ]]; then
  cd -- "$2"
  shift 2
  export HOME="$PWD" UAV_PLANAR_RUNS="$PWD/run outputs" UAV_PYTHON=mock_python
  uname() { echo Darwin; }
  mock_python() {
    if [[ "$1" == -c ]]; then return 0; fi
    [[ "$1" == -B && "$2" == -I ]] || exit 1
    case "$4" in
      pack) echo snapshot ;;
      receive) [[ "$(cat)" == telemetry ]] || exit 1; mkdir -p "$5" ;;
      "$UAV_PLANAR_RUNS/live_runs/$fixture")
        [[ -d "$4" && "$5" == --output && "$6" == "$4/independent_verification.json" ]] || exit 1
        echo verified >> events ;;
      *) exit 1 ;;
    esac
  }
  limactl() {
    case "$1" in
      list) if [[ -s state ]]; then echo "uav-nav $(cat state)"; fi ;;
      start)
        echo "start $3" >> events
        echo Running > state ;;
      shell)
        [[ "$2 $3 $4 $5 $6" == '--workdir=/ -- uav-nav bash -c' ]] || exit 1
        case "$8" in
          initialize) "$BASH" -c "$7" ;;
          deploy)
            [[ "$(cat)" == snapshot && ! -f busy ]] || exit 1
            mkdir -p uav-nav-runtime
            echo deployed >> events ;;
          bootstrap)
            # Execute the launcher's actual retry logic with a stub installer.
            bash() {
              [[ "$1" == "$HOME/uav-nav-runtime/current/project/setup/bootstrap-ubuntu.sh" && "$2" == install ]] || exit 1
              echo install >> events
              [[ ! -f interrupted ]] || return 1
              : > ready
            }
            printf '%s\n' "$7" > bootstrap.sh
            (source ./bootstrap.sh) ;;
          ubuntu)
            shift 8
            echo "$*" >> events
            [[ -f ready ]] || exit 1
            if [[ "$1" == capture ]]; then printf 'UAV_CAPTURE_RUN_ID=%s\r\n' "$fixture"; fi ;;
          export) [[ "$9" == "$fixture" ]] || exit 1; echo telemetry ;;
          *) exit 1 ;;
        esac ;;
      *) exit 1 ;;
    esac
  }
  if ! command -v tee >/dev/null; then tee() { cat > "$1"; cat "$1"; }; fi
  source "$HOME/setup/macos/start.command" "$@"
  exit
fi

sandbox="$(mktemp -d "${TMPDIR:-/tmp}/mac-launcher.XXXXXXXX")"
trap 'rm -rf -- "$sandbox"' EXIT
mkdir -p "$sandbox/setup/macos"
cp "$dir/start.command" "$sandbox/setup/macos/"
printf '%s\n' 'echo "planar $1" >> events' > "$sandbox/setup/planar.sh"
run() {
  "$BASH" "$dir/test_launcher.sh" --test-child "$sandbox" "$@"
}
reject() {
  if run "$@" > "$sandbox/output" 2>&1; then
    echo "Unexpected success for $*" >&2
    exit 1
  fi
}
expect() {
  [[ "$(cat "$sandbox/events")" == "$1" ]] || { cat "$sandbox/events" >&2; exit 1; }
  : > "$sandbox/events"
}

: > "$sandbox/busy"
reject prepare
expect 'start --name=uav-nav'
rm -- "$sandbox/busy"
: > "$sandbox/interrupted"
reject capture
expect $'deployed\ninstall'
rm -- "$sandbox/interrupted"
run full
expect $'planar full\ndeployed\ninstall\npreflight\ncapture\nverified'
echo Stopped > "$sandbox/state"
run live --duration 25
expect $'start uav-nav\ndeployed\npreflight\nstart --duration 25'
rm -- "$sandbox/ready"
reject live
expect $'deployed\npreflight'
: > "$sandbox/busy"
reject prepare
reject live --duration 00
echo Broken > "$sandbox/state"
reject capture
expect ''
echo 'Mac launcher control flow passed using a simulated Lima guest.'
