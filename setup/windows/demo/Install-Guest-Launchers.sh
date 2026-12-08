#!/usr/bin/env bash
set -euo pipefail

bundle="${1:-}"
if [[ $# -ne 1 || ! "$bundle" =~ ^ubuntu-launchers-[0-9]{8}-[0-9]{6}-[a-f0-9]{8}\.tar$ ]]; then
  printf '%s\n' 'Invalid guest launcher bundle name.' >&2
  exit 2
fi

state="$HOME/uav-nav-runtime"
archive="$state/$bundle"
current="$(readlink -f -- "$state/current")"
if [[ "$current" != "$state/"* || ! -f "$current/project/simulation/run.sh" || ! -f "$archive" || -L "$archive" ]]; then
  printf '%s\n' 'The managed Ubuntu project or launcher archive is missing.' >&2
  exit 1
fi

exec 9>"$state/.windows-launcher-install.lock"
flock -x 9
stage="$(mktemp -d "$state/.windows-launchers.XXXXXXXX")"
trap 'rm -rf -- "$stage"; rm -f -- "$archive"' EXIT
files=(ubuntu-start.sh control.py desktop-action.sh install-desktop.sh)
tar -xf "$archive" -C "$stage" -- "${files[@]}"

for file in "${files[@]}"; do
  [[ -f "$stage/$file" && ! -L "$stage/$file" && -f "$current/$file" && ! -L "$current/$file" ]] || {
    printf 'Missing or unexpected managed launcher file: %s\n' "$file" >&2
    exit 1
  }
  if [[ "$file" == *.sh ]]; then bash -n "$stage/$file"; fi
done
python3 -c 'import ast, pathlib, sys; ast.parse(pathlib.Path(sys.argv[1]).read_text())' "$stage/control.py"

changed=()
for file in "${files[@]}"; do
  if ! cmp -s -- "$stage/$file" "$current/$file"; then changed+=("$file"); fi
done
if ((${#changed[@]})); then
  mkdir -p -- "$state/launcher-backups"
  backup="$(mktemp -d "$state/launcher-backups/$(date -u +%Y%m%dT%H%M%SZ)-XXXXXXXX")"
  for file in "${changed[@]}"; do cp -p -- "$current/$file" "$backup/$file"; done
  for file in "${changed[@]}"; do
    install -m 755 -- "$stage/$file" "$stage/$file.new"
    mv -f -- "$stage/$file.new" "$current/$file"
  done
  printf 'Previous launcher files saved at %s\n' "$backup"
fi

runtime="/run/user/$(id -u)"
if [[ -S "$runtime/bus" ]]; then
  export XDG_RUNTIME_DIR="$runtime" DBUS_SESSION_BUS_ADDRESS="unix:path=$runtime/bus"
fi
if ! bash "$current/install-desktop.sh"; then
  for file in "${changed[@]}"; do
    cp -p -- "$backup/$file" "$stage/$file.previous"
    mv -f -- "$stage/$file.previous" "$current/$file"
  done
  printf '%s\n' 'The desktop installer failed. The previous managed launcher files were restored.' >&2
  exit 1
fi
