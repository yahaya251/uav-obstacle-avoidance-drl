#!/usr/bin/env bash
# Run over the pinned flight-guest SSH connection, after bootstrap.sh.
set -euo pipefail
die() { printf '%s\n' "$*" >&2; exit 1; }
[[ $# -eq 2 && "$1" =~ ^ubuntu-launchers-[0-9]{8}-[0-9]{6}-[a-f0-9]{8}\.tar$ &&
   "$2" =~ ^[a-f0-9]{64}$ ]] || die 'Invalid passive simulator archive arguments.'
state="$HOME/uav-nav-runtime"
archive="$state/$1"
current="$state/current"
[[ -d "$state" && ! -L "$state" && -f "$archive" && ! -L "$archive" ]] ||
    die 'Missing managed guest runtime or passive simulator archive.'
exec 9>"$state/.windows-launcher-install.lock"
flock -x 9
stage="$(mktemp -d "$state/.passive-stage.XXXXXXXX")"
trap 'rm -rf -- "$stage"; rm -f -- "$archive"' EXIT
printf '%s  %s\n' "$2" "$archive" | sha256sum --check --status ||
    die 'Passive simulator archive failed SHA-256 verification.'
mkdir "$stage/release"
tar --no-same-owner -xf "$archive" -C "$stage/release"
(
    cd "$stage/release"
    [[ -f project/simulation/run.sh && -f ubuntu-start.sh && -f install-desktop.sh ]] ||
        die 'Incomplete passive simulator archive.'
    for file in *.sh project/{setup,simulation}/*.sh; do
        bash -n "$file"
        chmod 755 "$file"
    done
    python3 -B -c 'import ast, pathlib
for path in pathlib.Path(".").rglob("*.py"):
    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))'
    find . -type f -print0 | sort -z | xargs -0 sha256sum > "$stage/manifest"
    mv "$stage/manifest" .passive-checksums
)

# Keep previous releases for rollback. Never replace a private workspace or
# switch a running simulator to a different revision underneath its launcher.
previous=''
if [[ -e "$current" || -L "$current" ]]; then
    previous="$(readlink -f -- "$current")"
    [[ -L "$current" && "$previous" == "$state"/passive-* && -f "$previous/.passive-checksums" ]] ||
        die 'Existing guest deployment preserved. Use a fresh VM or specify -WorkspaceWindowsDirectory for a packaged workspace.'
    if cmp -s "$stage/release/.passive-checksums" "$current/.passive-checksums" &&
       (cd "$current" && sha256sum --check --status .passive-checksums); then
        bash "$current/install-desktop.sh"
        exit 0
    fi
fi
exec 8>"$state/active-run.lock"
flock -n 8 || die 'A passive simulation is running. Finish it before updating the simulator.'
release="$(mktemp -d "$state/passive-XXXXXXXX")"
mv -T "$stage/release" "$release"
ln -s "$release" "$stage/current"
mv -Tf "$stage/current" "$current"
if ! bash "$current/install-desktop.sh"; then
    if [[ -n "$previous" ]]; then
        ln -s "$previous" "$stage/previous"
        mv -Tf "$stage/previous" "$current"
    else
        unlink "$current"
    fi
    die 'Desktop installation failed. The previous deployment was preserved.'
fi
printf 'Passive simulator installed in %s\n' "$release"
