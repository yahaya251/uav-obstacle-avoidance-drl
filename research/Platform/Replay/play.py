"""Render logged navigation samples in Gazebo without any flight-control connections."""

import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
NAMES = ("APF", "PPO")
DT = .16


def checked_trace(flight, goal):
    trace = flight["trace"]
    if not flight["integration_pass"] or not 10 <= len(trace) <= 500:
        raise ValueError("Incomplete flight or integration check")
    previous = -1.
    for t, x, y, z, phase in trace:
        if (phase != "nav" or not 0 <= t <= 24.3 or previous >= t
                or not max(abs(x), abs(y)) <= 6.1 or not 0. <= z <= 6.
                or not all(map(math.isfinite, (x, y)))):
            raise ValueError("Invalid phase, ordering or measured pose")
        previous = t
    if abs(previous-flight["nav_s"]) > .00011 or not math.isfinite(flight["nav_s"]):
        raise ValueError("End time does not match the recording")
    if flight["outcome"] == "success":
        if previous > 24 or math.dist(trace[-1][1:3], goal) > .35001:
            raise ValueError("Arrival is inconsistent with final position or time")
    elif flight["outcome"] == "timeout":
        if previous < 24:
            raise ValueError("Timeout before deadline")
    elif flight["outcome"] != "collision":
        raise ValueError("Unknown outcome")
    return trace


def scene(layout, pair):
    goal = layout["goal"]
    traces = [checked_trace(f, goal) for f in pair]
    duration = max(tr[-1][0] for tr in traces)
    offsets, last = [0, 0], [None, None]
    frames = []
    # Freeze each endpoint while the other controller is still in flight.
    # The nav interval and time labels remain in measured simulation seconds.
    for frame in range(1 + math.ceil(duration/DT)):
        now = frame * DT
        poses = []
        for side, tr in enumerate(traces):
            i = offsets[side]
            while i+1 < len(tr) and tr[i+1][0] <= now:
                i += 1
            offsets[side] = i
            t, x, y, z, _ = tr[i]
            done = i == len(tr)-1
            was_done = bool(frames and frames[-1][side][4])
            draw = not was_done and (last[side] is None or done
                                     or math.dist(last[side], (x,y)) > .12)
            if draw:
                last[side] = x, y
            poses.append([x, y, z, draw, done, t, math.dist([x, y], goal)])
        frames.append(poses)
    if not all(p[4] for p in frames[-1]):
        raise ValueError("Unrendered terminal sample")
    label = {"u_stress":"Regression", "u_trap":"Recess"}.get(
        layout["family"], layout["family"].replace("_"," ").title())
    return dict(id=layout["id"], goal=goal, title=f"{label}   /   {layout['layout_seed']}",
                obstacles=layout["obstacles"], frames=frames, duration=duration,
                outcomes=[f["outcome"] for f in pair])


def prepare(data):
    layouts = data["layouts"]
    count = 9 if data["runs"].get("regression") else 6
    if (data["profile"] != "qingyun2" or data["verified"] is not True
            or len(layouts) != count or len({r["id"] for r in layouts}) != count
            or len(data["flights"]) != count*2):
        raise ValueError("Expected verified paired Qingyun-2 flights")
    if count == 9 and [r["layout_seed"] for r in layouts[6:]] != [91000,91005,91020]:
        raise ValueError("Regression starts changed")
    flights = {(r["layout"],r["method"]):r for r in data["flights"]}
    if set(flights) != {(r["id"], method) for r in layouts for method in NAMES}:
        raise ValueError("Unmatched layouts or controllers")
    rows = [scene(row,[flights[(row["id"], k)] for k in NAMES]) for row in layouts]
    model = data["vehicle"]
    air, laser, proxy = (model[k] for k in ("airframe","lidar","proxy"))
    length, width, height = air["envelope_m"]
    dims = dict(span=air["wheelbase_m"],length=length,width=width,height=height,
                rotor=proxy["rotor_radius_m"],rotorZ=proxy["rotor_z_m"],
                laserZ=laser["sim_origin_body_m"][2],
                housing=laser["housing_m"][0],housingHeight=laser["housing_m"][2],
                pitch=math.radians(laser["driver_rpy_deg"][1]),
                yaw=math.radians(laser["driver_rpy_deg"][2]))
    trails = max(sum(f[side][3] for f in row["frames"]) for side in (0,1) for row in rows)
    return dict(scenes=rows, dims=dims, posts=max(len(r["obstacles"]) for r in rows), trails=trails)


def arena():
    from arena import val, EXAMPLE

    sdf=ET.Element("sdf",version="1.9")
    w=ET.SubElement(sdf,"world",name="recorded_px4")
    ph=ET.SubElement(w,"physics",name="replay",type="ignored")
    val(ph,"max_step_size",.04)
    val(ph,"real_time_factor",1.)
    for f,s in [("physics","Physics"),("scene-broadcaster","SceneBroadcaster")]:
        ET.SubElement(w,"plugin",filename="gz-sim-"+f+"-system",name="gz::sim::systems::"+s)
    scene=ET.SubElement(w,"scene")
    val(scene,"ambient",".70 .74 .78 1")
    val(scene,"background",".055 .09 .145 1")
    val(scene,"shadows","false")
    val(scene,"grid","false")
    w.append(ET.parse(EXAMPLE).find("world/light"))
    # The client plugin owns the arena visuals. The server supplies an
    # isolated Gazebo world and has no PX4 or actuator components.
    ET.ElementTree(sdf).write(HERE/"recorded.sdf",encoding="utf-8",xml_declaration=True)


def configure_gui(view):
    from screen import configure
    conf = configure(HERE)
    text = conf.read_text()
    text = text.replace("0 -6.7 17.2 0 1.193", "0 -7.5 18.7 0 1.18")
    text = text.replace("<background_color>0.8 0.8 0.8</background_color>",
                        "<background_color>0.04 0.088 0.15</background_color>")
    text = text.replace("1560</width>", "1770</width>").replace("900</height>", "965</height>")
    text = re.sub(r'<plugin filename="(?:MarkerManager|WorldStats|GzSceneManager)"[^>]*>.*?</plugin>',
                  "", text, flags=re.S)
    if view == "fixed":
        text = text.split('<plugin filename=')[0]
    else:
        text = text.replace("1770</width>", "968</width>").replace("965</height>", "555</height>")
    text += """
<plugin filename="QingyunReplay" name="Recorded flight">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">1</property>
    <property key="height" type="double">1</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
"""
    conf.write_text(text)
    return conf


def play(prepared):
    valid = Path("/home/uav/uav-nav-runtime/fst")
    folder = HERE.parent
    if (folder.parent.parent != valid or folder.name != "Display"
            or not re.fullmatch(r"gui-qy-[a-f0-9]{10}", folder.parent.name)
            or not re.fullmatch(r"play-(?:fixed|orbit)-[A-Za-z0-9]{8}", HERE.name)):
        raise RuntimeError("Use the managed simulation desktop")
    sys.path.insert(0, str(HERE))
    os.chdir(HERE)
    os.environ.update(GZ_IP="127.0.0.1", GZ_PARTITION=f"wia_replay_local_{os.getpid()}",
                      QT_QPA_PLATFORM="xcb", LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="2",
                      WIA_REPLAY_DIR=str(HERE), GZ_GUI_PLUGIN_PATH=str(HERE))
    view = os.environ.get("WIA_REPLAY_VIEW","fixed")
    if view not in ("fixed","orbit") or not HERE.name.startswith("play-"+view+"-"):
        raise ValueError("Choose fixed or orbit")
    os.environ["WIA_REPLAY_VIEW"] = view
    # Synchronize the Qt overlay and the Gazebo scene on software graphics.
    # A separate Qt render thread can otherwise show the previous caption
    # on the first frame of a new layout. Gazebo retains its own render thread.
    os.environ["QSG_RENDER_LOOP"] = "basic"
    if view == "fixed":
        os.environ["QT_QUICK_BACKEND"] = "software"
    from gz.transport13 import Node
    arena()
    conf = configure_gui(view)
    (HERE/"frames.json").write_text(json.dumps(prepared, allow_nan=False, separators=(",",":")))
    node = Node()
    server = subprocess.Popen(["gz","sim","-s","-r",HERE/"recorded.sdf"])
    try:
        for _ in range(160):
            if server.poll() is not None:
                raise RuntimeError("Replay server stopped")
            if any("/world/recorded_px4" in k for k in node.topic_list()):
                break
            time.sleep(.5)
        else:
            raise RuntimeError("Replay world unavailable")
        subprocess.run(["gz","sim","-g","--render-engine","ogre","--gui-config",conf],check=True)
    finally:
        if server.poll() is None:
            server.terminate()
            server.wait(timeout=20)


def main():
    prepared = prepare(json.loads((HERE/"pairs.json").read_bytes()))
    print("Verified",len(prepared["scenes"]),"paired scenes,",
          sum(len(r["frames"]) for r in prepared["scenes"]),"paired frames")
    if sys.argv[1:] == ["--check"]:
        return
    if sys.argv[1:]:
        raise SystemExit("Expected --check or no arguments")
    signal.signal(signal.SIGTERM, lambda *_:sys.exit(0))
    play(prepared)


if __name__ == "__main__":
    main()
