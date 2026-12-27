#!/usr/bin/env bash
# Build the local Gazebo Sim 8 replay plugin inside the managed guest.
set -euo pipefail
cd "$(dirname "$0")"
umask 077
packages=(gz-gui8 gz-rendering8 gz-plugin2 Qt5Core Qt5Qml Qt5Quick Qt5QuickControls2)
pkg-config --print-errors --exists "${packages[@]}"
for cmd in moc rcc g++;do command -v "$cmd" >/dev/null;done
cat > replay.qrc <<'XML'
<RCC><qresource prefix="/QingyunReplay">
  <file>QingyunReplay.qml</file>
  <file>Overlay.qml</file>
</qresource></RCC>
XML
moc QingyunReplay.cc -o QingyunReplay.moc
rcc replay.qrc -o resources.cc
# pkg-config controls the local Gazebo and Qt ABI.
# shellcheck disable=SC2046
g++ -std=c++17 -fPIC -O1 -Wall -Wextra -shared -Wl,-z,defs \
    -o libQingyunReplay.so.new QingyunReplay.cc resources.cc \
    $(pkg-config --cflags --libs "${packages[@]}")
mv -- libQingyunReplay.so.new libQingyunReplay.so
