#!/usr/bin/env python3
"""Set the WIA3002 QEMU monitor to 1920x1080 and save it for GNOME login."""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import time
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

from gi.repository import Gio, GLib


WIDTH, HEIGHT = 1920, 1080
UNIT = "wia3002-qemu-display.service"


def mode_is_active():
    current = subprocess.check_output(["xrandr", "--current"], text=True)
    return re.search(rf"current {WIDTH} x {HEIGHT}\b", current) is not None


def apply_display_mode():
    width, height = WIDTH, HEIGHT
    runtime = Path("/run/user") / str(os.getuid())
    os.environ.update(XDG_RUNTIME_DIR=str(runtime), DBUS_SESSION_BUS_ADDRESS=f"unix:path={runtime / 'bus'}")
    desktop = dict(
        line.split("=", 1)
        for line in subprocess.check_output(["systemctl", "--user", "show-environment"], text=True).splitlines()
        if line.startswith(("DISPLAY=", "XAUTHORITY="))
    )
    if not desktop.get("DISPLAY"):
        raise RuntimeError("Start and sign in to the Ubuntu X11 desktop first.")
    os.environ.update(desktop)
    name = "org.gnome.Mutter.DisplayConfig"
    proxy = Gio.DBusProxy.new_for_bus_sync(
        Gio.BusType.SESSION, Gio.DBusProxyFlags.NONE, None, name, "/org/gnome/Mutter/DisplayConfig", name, None,
    )
    _, monitors, _, _ = proxy.call_sync("GetCurrentState", None, Gio.DBusCallFlags.NONE, 5000, None).unpack()
    if len(monitors) != 1 or monitors[0][0][2] != "QEMU Monitor":
        raise RuntimeError("Expected the single QEMU monitor in the managed Ubuntu guest.")
    spec, modes, _ = monitors[0]
    connector, vendor, product, serial = spec
    candidates = [mode for mode in modes if mode[1:3] == (width, height)]
    if not candidates:
        raise RuntimeError(f"QEMU has not exposed the requested {width}x{height} mode.")
    _, _, _, refresh, *_ = max(candidates, key=lambda mode: mode[3])
    rate = f"{refresh:.3f}"

    path = Path(os.environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config"))) / "monitors.xml"
    path.parent.mkdir(parents=True, exist_ok=True)
    root = ET.parse(path).getroot() if path.exists() else ET.Element("monitors", version="2")
    if root.tag != "monitors" or root.get("version") != "2":
        raise RuntimeError("The saved GNOME monitor file has an unsupported format.")
    identity = dict(zip(("connector", "vendor", "product", "serial"), (connector, vendor, product, serial)))
    physical = None
    for configuration in root.findall("configuration"):
        saved = configuration.findall("logicalmonitor/monitor")
        if len(saved) == 1 and all(saved[0].findtext(f"monitorspec/{key}") == value for key, value in identity.items()):
            physical = saved[0]
            break
    if physical is None:
        logical = ET.SubElement(ET.SubElement(root, "configuration"), "logicalmonitor")
        for key, value in (("x", "0"), ("y", "0"), ("scale", "1"), ("primary", "yes")):
            ET.SubElement(logical, key).text = value
        physical = ET.SubElement(logical, "monitor")
        specification = ET.SubElement(physical, "monitorspec")
        for key, value in identity.items():
            ET.SubElement(specification, key).text = value

    mode = physical.find("mode")
    if mode is None:
        mode = ET.SubElement(physical, "mode")
    desired = {"width": str(width), "height": str(height), "rate": rate}
    changed = False
    for key, value in desired.items():
        element = mode.find(key)
        if element is None:
            element = ET.SubElement(mode, key)
        if element.text != value:
            element.text = value
            changed = True

    if not mode_is_active():
        subprocess.run(["xrandr", "--output", connector, "--mode", f"{width}x{height}", "--rate", rate], check=True)
    if not mode_is_active():
        raise RuntimeError("The Ubuntu desktop did not apply the requested mode.")
    if changed:
        backup = path.with_name("monitors.xml.before-wia3002-1080p")
        if path.exists() and not backup.exists():
            shutil.copy2(path, backup)
        ET.indent(root)
        with NamedTemporaryFile(dir=path.parent, prefix=".wia3002-monitors-", delete=False) as pending:
            try:
                pending.write(ET.tostring(root, encoding="utf-8") + b"\n")
                pending.flush()
                os.replace(pending.name, path)
            finally:
                Path(pending.name).unlink(missing_ok=True)
    print(f"Ubuntu desktop: {width}x{height} at {rate} Hz. Saved to {path}.")


def install_login_service():
    home = Path.home()
    program = home / ".local/share/wia3002/save-ubuntu-display.py"
    program.parent.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).resolve()
    if source != program:
        shutil.copy2(source, program)
    units = home / ".config/systemd/user"
    units.mkdir(parents=True, exist_ok=True)
    (units / UNIT).write_text(
        "[Unit]\n"
        "Description=Apply the WIA3002 QEMU desktop mode after graphical login\n"
        "After=graphical-session-pre.target\n"
        "PartOf=graphical-session.target\n\n"
        "[Service]\n"
        "Type=exec\n"
        "ExecStart=/usr/bin/python3 %h/.local/share/wia3002/save-ubuntu-display.py --at-login\n"
        "RemainAfterExit=yes\n\n"
        "[Install]\n"
        "WantedBy=graphical-session.target\n",
        encoding="utf-8",
    )
    subprocess.run(["systemctl", "--user", "daemon-reload"], check=True)
    subprocess.run(["systemctl", "--user", "enable", UNIT], check=True)
    print(f"Enabled {UNIT} for the next graphical login.")


def apply_after_login():
    # GTK can advertise its logical window size while the desktop is starting.
    time.sleep(4)
    deadline = time.monotonic() + 60
    while True:
        try:
            apply_display_mode()
            time.sleep(3)
            if mode_is_active():
                return
            error = RuntimeError("The QEMU window changed the mode during desktop startup.")
        except (RuntimeError, GLib.Error, subprocess.CalledProcessError) as exc:
            error = exc
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Could not restore the saved Ubuntu display mode: {error}")
        time.sleep(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument("--install-login", action="store_true", help="apply now and save a graphical-login service")
    operation.add_argument("--at-login", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.at_login:
            apply_after_login()
        else:
            apply_display_mode()
            if args.install_login:
                install_login_service()
    except (RuntimeError, GLib.Error, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error)) from error


if __name__ == "__main__":
    main()
