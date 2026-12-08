#!/usr/bin/env python3
"""Set the WIA3002 QEMU monitor to 1920x1080 and save it for GNOME login."""

import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

from gi.repository import Gio


def main():
    width, height = 1920, 1080
    desktop = dict(
        line.split("=", 1)
        for line in subprocess.check_output(["systemctl", "--user", "show-environment"], text=True).splitlines()
        if line.startswith(("DISPLAY=", "XAUTHORITY="))
    )
    if not desktop.get("DISPLAY"):
        raise SystemExit("Start and sign in to the Ubuntu X11 desktop first.")
    runtime = Path("/run/user") / str(os.getuid())
    os.environ.update(desktop, XDG_RUNTIME_DIR=str(runtime), DBUS_SESSION_BUS_ADDRESS=f"unix:path={runtime / 'bus'}")
    name = "org.gnome.Mutter.DisplayConfig"
    proxy = Gio.DBusProxy.new_for_bus_sync(
        Gio.BusType.SESSION, Gio.DBusProxyFlags.NONE, None, name, "/org/gnome/Mutter/DisplayConfig", name, None,
    )
    _, monitors, _, _ = proxy.call_sync("GetCurrentState", None, Gio.DBusCallFlags.NONE, 5000, None).unpack()
    if len(monitors) != 1 or monitors[0][0][2] != "QEMU Monitor":
        raise SystemExit("Expected the single QEMU monitor in the managed Ubuntu guest.")
    spec, modes, _ = monitors[0]
    connector, vendor, product, serial = spec
    candidates = [mode for mode in modes if mode[1:3] == (width, height)]
    if not candidates:
        raise SystemExit(f"QEMU has not exposed the requested {width}x{height} mode.")
    _, _, _, refresh, *_ = max(candidates, key=lambda mode: mode[3])
    rate = f"{refresh:.3f}"

    path = Path(os.environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config"))) / "monitors.xml"
    path.parent.mkdir(parents=True, exist_ok=True)
    root = ET.parse(path).getroot() if path.exists() else ET.Element("monitors", version="2")
    if root.tag != "monitors" or root.get("version") != "2":
        raise SystemExit("The saved GNOME monitor file has an unsupported format.")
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

    subprocess.run(["xrandr", "--output", connector, "--mode", f"{width}x{height}", "--rate", rate], check=True)
    live = subprocess.check_output(["xrandr", "--current"], text=True)
    if not re.search(rf"current {width} x {height}\b", live):
        raise SystemExit("The Ubuntu desktop did not apply the requested mode.")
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


if __name__ == "__main__":
    main()
