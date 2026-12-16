#!/bin/bash
# Apple Silicon host. The Lima workflow uses the passive, disarmed SITL monitor.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd -- "$here/../.." && pwd -P)"
export PATH="$PATH:/opt/homebrew/bin:/usr/local/bin"
export UAV_PLANAR_RUNS="${UAV_PLANAR_RUNS:-$repo/runs/macos}"
vm=uav-nav
action="${1:-help}"
if (( $# )); then shift; fi

fail() { printf '%s\n' "$*" >&2; exit 1; }
usage() {
  printf '%s\n' \
    'Usage: bash setup/macos/start.command ACTION' \
    '  setup-benchmark | core | benchmark [smoke|exploratory|confirmation] | full' \
    '  prepare | status | shell | stop-vm | preflight' \
    '  live [--duration SECONDS] | capture | check [--record] | scan [--record]' \
    '  simulation-status | stop-sim | dashboard | qgc | data' \
    '  runs [--completed] | export-live RUN_ID' \
    'The first prepare, live, capture or full run creates a dedicated Lima guest' \
    'and installs Ubuntu dependencies inside it. Pre-existing VMs need manual setup.'
}

case "$action" in
  help|-h|--help) usage; exit 0 ;;
  benchmark) [[ $# -le 1 && ${1:-smoke} =~ ^(smoke|exploratory|confirmation)$ ]] || exit 2 ;;
  live) [[ $# == 0 || ( $# == 2 && $1 == --duration && $2 =~ ^[1-9][0-9]*$ ) ]] || exit 2 ;;
  check|scan) [[ $# == 0 || ( $# == 1 && $1 == --record ) ]] || exit 2 ;;
  runs) [[ $# == 0 || ( $# == 1 && $1 == --completed ) ]] || exit 2 ;;
  export-live) [[ $# == 1 ]] || exit 2 ;;
  setup-benchmark|core|full|prepare|status|shell|stop-vm|preflight|capture|simulation-status|stop-sim|dashboard|qgc|data)
    [[ $# == 0 ]] || exit 2 ;;
  *) usage >&2; exit 2 ;;
esac
[[ "$(uname -s)" == Darwin ]] || fail 'Run these launchers on macOS.'

planar() { "$BASH" "$repo/setup/planar.sh" "$1"; }
case "$action" in
  setup-benchmark) planar setup; exit ;;
  core) planar core; exit ;;
  benchmark) planar "${1:-smoke}"; exit ;;
  data) mkdir -p "$UAV_PLANAR_RUNS"; exec /usr/bin/open "$UAV_PLANAR_RUNS" ;;
  dashboard) exec /usr/bin/open 'http://127.0.0.1:8086/' ;;
  qgc) exec /usr/bin/open -a QGroundControl ;;
esac

command -v limactl >/dev/null || fail 'Install Lima on Apple Silicon with brew install lima for passive simulation.'
guest() { limactl shell --workdir=/ -- "$vm" "$@"; }
ubuntu() {
  guest bash -c 'exec bash "$HOME/uav-nav-runtime/current/ubuntu-start.sh" "$@"' ubuntu "$@"
}
python_host() {
  local candidate
  for candidate in "${UAV_PYTHON:-}" "${UAV_PLANAR_VENV:-$repo/.venv}/bin/python" python3.12 python3.11 python3; do
    if [[ -n "$candidate" ]] && "$candidate" -c 'import sys; sys.exit(sys.version_info < (3, 11))' 2>/dev/null; then
      "$candidate" -B -I "$@"
      return
    fi
  done
  fail 'Install Python 3.11 or newer to exchange simulator files.'
}

prepare() {
  local state
  state="$(limactl list --tty=false --format '{{.Name}} {{.Status}}' | awk -v name="$vm" '$1 == name {print $2}')"
  case "$state" in
    Running) ;;
    Stopped) limactl start --tty=false "$vm" ;;
    '')
      printf '%s\n' 'Creating a dedicated Lima VM for the Ubuntu simulation and its dependencies.'
      limactl start --tty=false --name="$vm" "$repo/setup/lima.yaml"
      # Remember ownership before transfer so a failed upload also remains retryable.
      guest bash -c 'mkdir -p "$HOME/uav-nav-runtime" && : > "$HOME/uav-nav-runtime/.lima-bootstrap-pending"' initialize ;;
    *) fail "Check the Lima instance before starting it. State: $state" ;;
  esac
  python_host "$here/bridge.py" pack | guest bash -c '
    set -euo pipefail
    state="$HOME/uav-nav-runtime"
    mkdir -p "$state/deployments"
    if [[ -e "$state/current" && ! -L "$state/current" ]]; then
      echo "Preserving unmanaged directory $state/current." >&2
      exit 1
    fi
    if [[ -r "$state/current/ubuntu-start.sh" ]] && bash "$state/current/ubuntu-start.sh" active-run </dev/null; then
      echo "Stop the existing simulation before deploying a new snapshot." >&2
      exit 1
    fi
    snapshot="$(mktemp -d "$state/deployments/mac.XXXXXXXX")"
    tar -xzf - -C "$snapshot"
    test -r "$snapshot/project/simulation/run.sh"
    test -r "$snapshot/ubuntu-start.sh"
    ln -s "$snapshot" "$snapshot/current"
    mv -Tf "$snapshot/current" "$state/current"
    if command -v xdg-user-dir >/dev/null; then
      bash "$state/current/install-desktop.sh"
    else
      echo "Ubuntu is running without desktop launchers."
    fi
    echo "Prepared the passive simulator in $state/current."
  ' deploy
  # Only guests created by this launcher may install packages automatically.
  # An interrupted installation leaves its marker in the guest for the next try.
  guest bash -c '
    set -euo pipefail
    state="$HOME/uav-nav-runtime"
    pending="$state/.lima-bootstrap-pending"
    if [[ -f "$pending" ]]; then
      echo "Installing Ubuntu simulator dependencies inside the Lima VM."
      bash "$state/current/project/setup/bootstrap-ubuntu.sh" install
      rm -f -- "$pending"
    fi
  ' bootstrap
}

preflight() {
  ubuntu preflight || fail 'Check the Ubuntu guest. For an unprovisioned guest, open the Ubuntu shell and run bash ~/uav-nav-runtime/current/project/setup/bootstrap-ubuntu.sh install.'
}

export_live() {
  local id="$1" target="$UAV_PLANAR_RUNS/live_runs/$1"
  [[ "$id" =~ ^live-[0-9]{8}T[0-9]{6}\.[0-9]{9}Z$ ]] || fail 'Invalid capture ID.'
  [[ ! -e "$target" && ! -L "$target" ]] || fail "A local copy already exists: $target"
  guest bash -c '
    set -euo pipefail
    cd -- "$HOME/uav-nav-runtime/runs/$1"
    shopt -s nullglob
    tar -czf - monitor/{monitor.csv,monitor.jsonl,status.json,run_summary.json} validation/{check,scan}-*.txt
  ' export "$id" </dev/null | python_host "$here/bridge.py" receive "$target"
  printf 'Saved passive telemetry to %s\n' "$target"
}

capture() (
  local log id target
  prepare
  preflight
  mkdir -p "$UAV_PLANAR_RUNS"
  log="$(mktemp "$UAV_PLANAR_RUNS/capture.XXXXXXXX")"
  ubuntu capture | tee "$log"
  id="$(tr -d '\r' < "$log" | sed -n 's/^UAV_CAPTURE_RUN_ID=//p')"
  export_live "$id"
  target="$UAV_PLANAR_RUNS/live_runs/$id"
  python_host "$repo/simulation/verify_capture.py" "$target" --output "$target/independent_verification.json"
)

case "$action" in
  full) planar full; capture ;;
  prepare) prepare ;;
  live) prepare; preflight; ubuntu start "$@" ;;
  capture) capture ;;
  simulation-status) ubuntu status ;;
  stop-sim) ubuntu stop ;;
  status) limactl list --tty=false "$vm" ;;
  shell) exec limactl shell --workdir=/ "$vm" ;;
  stop-vm) exec limactl stop --tty=false "$vm" ;;
  preflight) preflight ;;
  check|scan) ubuntu "$action" "$@" ;;
  export-live) export_live "$1" ;;
  runs)
    guest bash -c '
      shopt -s nullglob
      for run in "$HOME/uav-nav-runtime/runs"/live-*/; do
        if [[ "$1" != --completed || -f "$run/monitor/run_summary.json" ]]; then basename "$run"; fi
      done
    ' runs "${1:-}" ;;
esac
