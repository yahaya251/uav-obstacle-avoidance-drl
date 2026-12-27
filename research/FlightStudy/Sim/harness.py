"""Own one isolated PX4 SITL, Gazebo world and XRCE client session on the project VM."""
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess as sp
import sys
import time
import xml.etree.ElementTree as ET

HERE=Path(__file__).resolve().parent
ROOT=Path("/home/uav/uav_project")
PX=ROOT/"src/PX4-Autopilot"
BUILD=PX/"build/px4_sitl_default"
ASSETS=PX/"Tools/simulation/gz"
XRCE=ROOT/"install/xrce"
OUT=HERE/"capture"
WORLD="wia_link"
PLATFORM=(HERE/"qingyun2.json").is_file()
if PLATFORM:
    import airframe
    from platform_model import SPEC_HASH,command_params
MODEL=airframe.MODEL if PLATFORM else "wia_link_x500"
children=[]
streams=[]

import frozen
from arena import solid
flight=json.loads((HERE/"case.json").read_bytes())
if flight["method"] not in ("APF","PPO","PPO-v1"): raise RuntimeError("Unknown algorithm")
layout=frozen.load_layouts()[flight["layout"]]


def world():
    spec=ET.parse(ASSETS/"worlds/default.sdf")
    w=spec.find("world")
    w.set("name",WORLD)
    for p in w.findall("plugin"):
        w.remove(p)
    for filename,name in [("physics","Physics"),("user-commands","UserCommands"),
                          ("scene-broadcaster","SceneBroadcaster"),("imu","Imu"),
                          ("air-pressure","AirPressure"),("magnetometer","Magnetometer"),("navsat","NavSat")]:
        ET.SubElement(w,"plugin",filename="gz-sim-"+filename+"-system",name="gz::sim::systems::"+name)
    # The release runs in one isolated server. Cap simulated time advance
    # in the world itself, without changing firmware failsafes.
    w.find("physics/real_time_factor").text="0.40"
    w.find("physics/real_time_update_rate").text="100"
    ET.SubElement(w,"plugin",filename="libWiaPace.so",name="wia::Pace")
    board=ET.SubElement(w,"model",name="arenas")
    ET.SubElement(board,"static").text="true"
    link=ET.SubElement(board,"link",name="arena")
    w.remove(w.find("model[@name='ground_plane']"))
    solid(link,"floor",(0,0,-.05),".12 .2 .29 1",size="12.12 12.12 0.10",collision=True)
    # Keep the floor sensor at z=0 and extend the slab underneath the walls.
    floor=link.find("collision[@name='floor']")
    floor.find("pose").text="0 0 -1 0 0 0"
    floor.find("geometry/box/size").text="20 20 2"
    # Each inner face stays at +/-6 m. Overlap the corners and the slab.
    # The collision solid extends above the vertical simulation limit.
    for j,s in enumerate((-1,1)):
        solid(link,f"edge_x{j}",(7*s,0,4.5),".3 .5 .6 1",size="2 16 10",collision=True)
        solid(link,f"edge_y{j}",(0,7*s,4.5),".3 .5 .6 1",size="16 2 10",collision=True)
    for j,(x,y,r) in enumerate(layout["obstacles"]):
        solid(link,f"post{j}",(x,y,1.25),".99 .47 .11 1",radius=r,height=2.5,collision=True)
    solid(link,"goal",(*layout["goal"],.015),".11 .94 .40 1",radius=.35,height=.02)
    if PLATFORM:
        w.append(airframe.vehicle(ASSETS,layout))
    else:
        m=ET.SubElement(w,"include")
        ET.SubElement(m,"uri").text="model://x500"
        ET.SubElement(m,"name").text=MODEL
        ET.SubElement(m,"pose").text=" ".join(map(str,layout["start"]))+" .245 0 0 0"
    ET.indent(spec)
    spec.write(OUT/"world.sdf",encoding="utf-8",xml_declaration=True)
    from contact_check import instrument
    instrument(OUT/"world.sdf")

def launch(name,cmd,env,cwd=HERE):
    f=(OUT/(name+".log")).open("wb")
    streams.append(f)
    p=sp.Popen(list(map(str,cmd)),stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,
               env=env,cwd=cwd,start_new_session=True)
    children.append((name,p))
    print(name,"pid",p.pid,flush=True)
    return p

def verify():
    for name,p in children:
        if p.poll() is not None:
            raise RuntimeError(name+" stopped early, see "+str(OUT/(name+".log")))

def close():
    for _,p in reversed(children):
        if p.poll() is None:
            try: os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError: pass
    for _,p in reversed(children):
        try: p.wait(timeout=6)
        except sp.TimeoutExpired:
            try: os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError: pass
    for s in streams: s.close()

def main():
    if (not HERE.is_relative_to(Path("/home/uav/uav-nav-runtime")) or
        b"linux,dummy-virt" not in Path("/sys/firmware/devicetree/base/compatible").read_bytes()
        or os.environ["GZ_IP"]!="127.0.0.1" or os.environ["ROS_DOMAIN_ID"]!="76"
        or not os.environ["PX4_UXRCE_DDS_NS"].startswith("wia_sitl_")
        or os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")!=str(HERE/"local.xml")):
        raise RuntimeError("The project guest is required")
    if sp.run(["pgrep","-x","px4"],stdout=sp.DEVNULL).returncode==0:
        raise RuntimeError("A PX4 process is already running. Leave the other session untouched.")
    for port in [8891,14550,18570]:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
            s.bind(("127.0.0.1",port))
    OUT.mkdir()
    world()
    work=HERE/"px4-work"
    work.mkdir()
    (work/"etc").symlink_to(BUILD/"etc",target_is_directory=True)
    env=dict(os.environ,HEADLESS="1",PX4_GZ_STANDALONE="1",PX4_SYS_AUTOSTART="4001",
             PX4_GZ_WORLD=WORLD,PX4_GZ_MODEL_NAME=MODEL,PX4_SIM_MODEL="gz_x500",
             GZ_SIM_RESOURCE_PATH=str(ASSETS/"models")+":"+str(ASSETS/"worlds"),
             SDF_PATH=str(ASSETS/"models"),GZ_SIM_SYSTEM_PLUGIN_PATH=str(HERE.parents[1])+":"+str(BUILD/"build_gz")+
             ":"+os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH",""))
    for key in list(env):
        if key.startswith("PX4_PARAM_"): del env[key]
    bench={"case":flight,"type":"simulation-only","world":WORLD,"model":MODEL,"partition":env["GZ_PARTITION"],
           "ros_domain":76,"dds_namespace":env["PX4_UXRCE_DDS_NS"],"software":"PX4 SITL / Gazebo Sim 8 / ROS 2 Jazzy",
           "observer_binary_sha256":hashlib.sha256((HERE.parents[1]/"observe.so").read_bytes()).hexdigest(),
           "pace_binary_sha256":hashlib.sha256((HERE.parents[1]/"libWiaPace.so").read_bytes()).hexdigest(),
           "firmware_sha256":hashlib.sha256((BUILD/"bin/px4").read_bytes()).hexdigest(),
           "files":{p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in [*HERE.glob("*.py"),*HERE.glob("*.json"),HERE/"start.sh",HERE/"local.xml",HERE/"pace.cc",HERE/"observe.cc",OUT/"world.sdf"]}}
    if PLATFORM:
        airframe.apply_sitl(env)
        bench.update(platform=SPEC_HASH,px4_params=command_params(),
          lidar_binary_sha256=hashlib.sha256((HERE.parents[1]/"libWiaMid360.so").read_bytes()).hexdigest())
        for name in ("mid360.cc","mid360_receiver.hh","build_platform.py"):
            bench["files"][name]=hashlib.sha256((HERE.parents[1]/name).read_bytes()).hexdigest()
    (OUT/"session.json").write_text(json.dumps(bench,indent=2)+"\n")
    launch("gazebo",["gz","sim","-s","-r","-v","3",OUT/"world.sdf"],env)
    for _ in range(42):
        time.sleep(1)
        verify()
        if "/world/"+WORLD+"/" in sp.run(["gz","topic","-l"],env=env,stdout=sp.PIPE,text=True,timeout=30).stdout:
            break
    else: raise RuntimeError("Gazebo world is unavailable")
    for _ in range(20):
        if "WIA paced physics active" in (OUT/"gazebo.log").read_text(errors="replace"):break
        time.sleep(.5)
    else:raise RuntimeError("Wall-clock pacer not active")
    ae=dict(env,LD_LIBRARY_PATH=str(XRCE/"lib")+":"+env.get("LD_LIBRARY_PATH",""))
    launch("agent",[XRCE/"bin/MicroXRCEAgent","udp4","-p","8891"],ae)
    firmware=launch("px4",[BUILD/"bin/px4","-d","-w",work],env,work)
    client=launch("feedback",[sys.executable,"-B","-u",HERE/"feedback.py",str(firmware.pid)],env)
    deadline=time.monotonic()+500
    while client.poll() is None and time.monotonic()<deadline:
        time.sleep(1)
        if client.poll() is None: verify()
    if client.poll()!=0 or not (OUT/"result.json").exists():
        raise RuntimeError("No verified flight, check feedback.log and px4.log")
    print((OUT/"result.json").read_text())

if __name__=="__main__":
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(3))
    try: main()
    finally: close()
