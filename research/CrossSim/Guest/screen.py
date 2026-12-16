"""Only the display consumes marker samples. Physics and scoring ignore the GUI."""
import math
import os
from pathlib import Path
import re
import subprocess
import time


def configure(out):
    src = Path.home()/".gz/sim/8/gui.config"
    if not src.is_file():
        src = Path("/usr/share/gz/gz-sim8/gui/gui.config")
    config = src.read_text()
    plugins = {"MinimalScene","GzSceneManager","InteractiveViewControl",
               "CameraTracking","MarkerManager","WorldStats"}
    def keep(match):
        return match[0] if match[1] in plugins else ""
    config = re.sub(r'<plugin filename="([^"]+)".*?</plugin>',keep,config,flags=re.S)
    config = re.sub(r'<camera_pose>.*?</camera_pose>',
                    '<camera_pose>0 -6.7 17.2 0 1.193 1.57079633</camera_pose>',config)
    config = re.sub(r'<engine>.*?</engine>','<engine>ogre</engine>',config)
    config = re.sub(r'<width>.*?</width>','<width>1560</width>',config, count=1)
    config = re.sub(r'<height>.*?</height>','<height>900</height>',config, count=1)
    config = config.replace('show_again="true"','show_again="false"')
    config = config.replace('material_theme="Light"','material_theme="Dark"')
    config = config.replace('<dialog_on_exit>true','<dialog_on_exit>false')
    path = out/"flight.config"
    path.write_text(config)
    return path


class Display:
    def __init__(self, out, node):
        self.last = {}
        env = dict(os.environ, QT_QPA_PLATFORM="xcb", LIBGL_ALWAYS_SOFTWARE="1",
                   LP_NUM_THREADS="2", GZ_SIM_RESOURCE_PATH=str(out))
        self.gui = subprocess.Popen(["gz","sim","-g","--render-engine","ogre",
                                     "--gui-config",str(configure(out))],env=env)
        self.markers = subprocess.Popen([str(Path(__file__).with_name("trail"))],
                                        stdin=subprocess.PIPE, text=True,bufsize=1)
        for _ in range(180):
            if self.gui.poll() is not None:
                raise RuntimeError("Could not start Gazebo GUI")
            if "/marker" in node.service_list():
                print("Gazebo marker service connected",flush=True)
                time.sleep(2)
                break
            time.sleep(.5)
        else:
            print("No marker service found yet. Measured CSV remains active.",flush=True)

    def closed(self):
        return self.gui.poll() is not None

    def clear(self):
        self.last.clear()
        self.markers.stdin.write("clear 0 0 0\n")

    def trace(self, method, frame, x, y, z, phase):
        if method in self.last and math.dist(self.last[method], (x,y,z)) < .16:
            return
        self.last[method] = (x,y,z)
        self.markers.stdin.write(f"{method} {x} {y} {z}\n")
