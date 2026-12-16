#!/usr/bin/env bash
# Install a local, auto-login XFCE session only in a disposable NoCloud guest.
set -euo pipefail
[[ $(id -un) == uav && $HOME == /home/uav && $(arch) == aarch64 ]]
grep -qa linux,dummy-virt /sys/firmware/devicetree/base/compatible
test -f /var/lib/flight-seed
[[ $(hostname) == cleanarm ]]
export LANG=C.UTF-8
mkdir -p "$HOME/Desktop" "$HOME/.config/autostart"
cat > "$HOME/.config/autostart/flight-display.desktop" <<'EOF'
[Desktop Entry]
Name=Flight display
Type=Application
Exec=/bin/sh -c "xset s off && xset -dpms; xrandr -s 1920x1080; dbus-update-activation-environment --systemd DISPLAY XAUTHORITY XDG_CURRENT_DESKTOP"
EOF
sudo install -d /etc/lightdm/lightdm.conf.d
sudo tee /etc/lightdm/lightdm.conf.d/90-flight.conf >/dev/null <<'EOF'
[Seat:*]
user-session=xfce
autologin-user=uav
autologin-user-timeout=0
allow-guest=false
EOF
install_packages() {
    sudo DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get -o DPkg::Lock::Timeout=3600 \
        -y --no-install-recommends install "$@"
}
install_packages xserver-xorg-core xserver-xorg-input-libinput x11-xserver-utils x11-utils xauth xinit \
    dbus-x11 dbus-user-session at-spi2-core adwaita-icon-theme fonts-dejavu-core fonts-liberation \
    xfce4-session xfwm4 xfce4-panel xfdesktop4 xfce4-settings xfce4-terminal \
    thunar gvfs gvfs-daemons xdg-utils xdg-user-dirs desktop-file-utils libgl1-mesa-dri
panels="$HOME/.config/xfce4/xfconf/xfce-perchannel-xml"
mkdir -p "$panels"
if [[ ! -f "$panels/xfce4-panel.xml" && -r /etc/xdg/xfce4/panel/default.xml ]]; then
    cp /etc/xdg/xfce4/panel/default.xml "$panels/xfce4-panel.xml"
fi
install_packages lightdm lightdm-gtk-greeter
sudo systemctl set-default graphical.target
sudo systemctl start lightdm
export DISPLAY=:0 XAUTHORITY="$HOME/.Xauthority"
XDG_RUNTIME_DIR="/run/user/$(id -u)"
export XDG_RUNTIME_DIR
export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
for _ in $(seq 1 120); do
    if pgrep -x -u "$USER" xfdesktop >/dev/null && xrandr --current >/dev/null 2>&1; then break; fi
    sleep 2
done
pgrep -x -u "$USER" xfdesktop >/dev/null
xrandr -s 1920x1080
xrandr --current | grep 'current 1920 x 1080'
dbus-update-activation-environment --systemd DISPLAY XAUTHORITY
install_packages epiphany-browser
xdg-mime default org.gnome.Epiphany.desktop text/html
xdg-mime query default text/html
echo 'Ubuntu GUI is ready.'
