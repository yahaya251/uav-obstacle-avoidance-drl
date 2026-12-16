"""Build an isolated Gazebo Sim 8 scene from this guest's installed X500 assets."""
import copy
import os
from pathlib import Path
import xml.etree.ElementTree as E

ASSETS=Path.home()/"uav_project/src/PX4-Autopilot/Tools/simulation/gz/models"
EXAMPLE=Path("/usr/share/gz/gz-sim8/worlds/multicopter_velocity_control.sdf")
COLOURS={"APF":"0.85 0.26 0.92 1","PPO":"0.04 0.85 0.85 1"}
OFFSETS={"APF":-6.45,"PPO":6.45}


def val(node, tag, text):
    item=node.find(tag)
    if item is None:
        item=E.SubElement(node,tag)
    item.text=str(text)
    return item


def solid(link,name,xyz,colour,*,size=None,radius=None,height=None,collision=False):
    for tag in (("visual","collision") if collision else ("visual",)):
        node=E.SubElement(link,tag,name=name)
        val(node,"pose"," ".join(str(v) for v in xyz)+" 0 0 0")
        geo=E.SubElement(node,"geometry")
        if size:
            val(E.SubElement(geo,"box"),"size",size)
        else:
            shape=E.SubElement(geo,"cylinder")
            val(shape,"radius",radius)
            val(shape,"length",height)
        if tag=="visual":
            mat=E.SubElement(node,"material")
            val(mat,"ambient",colour)
            val(mat,"diffuse",colour)
            val(node,"cast_shadows","false")


def make_vehicle(name,layout,offset):
    m=E.parse(ASSETS/"x500_base/model.sdf").find("model")
    m.attrib["name"]=name
    x,y=layout["start"]
    val(m,"pose",f"{x+offset} {y} 0.245 0 0 0")
    # Only replace the display meshes and unused sensors. Keep mass, joints and contacts.
    for link in m.findall("link"):
        for obj in list(link):
            if obj.tag in ("sensor","visual"):
                link.remove(obj)
    body=m.find("link[@name='base_link']")
    solid(body,"body",(0,0,.02),COLOURS[name],radius=.165,height=.12)
    for idx,link in enumerate(l for l in m.findall("link") if l.get("name","").startswith("rotor_")):
        solid(link,"disk",(0,0,.03),COLOURS[name],radius=.136,height=.033)
    solid(body,"band",(0,0,.135),COLOURS[name],radius=.255,height=.015)
    ctrl=E.parse(EXAMPLE).find(".//plugin[@name='gz::sim::systems::MulticopterVelocityControl']")
    val(ctrl,"robotNamespace",name)
    val(ctrl,"commandSubTopic","sim_velocity")
    val(ctrl,"comLinkName","base_link")
    motors=E.parse(ASSETS/"x500/model.sdf").findall("model/plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    if len(motors)!=4:
        raise ValueError("Unexpected X500 fixture")
    for i,(motor,rotor) in enumerate(zip(motors,ctrl.findall("rotorConfiguration/rotor"),strict=True)):
        val(motor,"robotNamespace",name)
        old=motor.find("motorNumber")
        if old is not None: motor.remove(old)
        val(motor,"actuator_number",i)
        val(rotor,"jointName",motor.findtext("jointName"))
        val(rotor,"forceConstant",motor.findtext("motorConstant"))
        val(rotor,"momentConstant",motor.findtext("momentConstant"))
        val(rotor,"direction",1 if motor.findtext("turningDirection")=="ccw" else -1)
        m.append(motor)
    m.append(ctrl)
    return m


def make_world(path,layout,display=False):
    sdf=E.Element("sdf",version="1.9")
    w=E.SubElement(sdf,"world",name="wia_cross")
    ph=E.SubElement(w,"physics",name="fixed",type="ignored")
    val(ph,"max_step_size",.004)
    val(ph,"real_time_factor",1.0 if display else 0.0)
    for filename,system in [("physics","Physics"),("scene-broadcaster","SceneBroadcaster")]:
        E.SubElement(w,"plugin",filename="gz-sim-"+filename+"-system",name="gz::sim::systems::"+system)
    val(w,"gravity","0 0 -9.81")
    scene=E.SubElement(w,"scene")
    val(scene,"ambient",".78 .78 .78 1")
    val(scene,"background",".08 .115 .18 1")
    val(scene,"grid","false")
    w.append(E.parse(EXAMPLE).find("world/light"))
    floor=E.SubElement(w,"model",name="arenas")
    val(floor,"static","true")
    link=E.SubElement(floor,"link",name="fixed_geometry")
    for name,dx in OFFSETS.items():
        solid(link,name+"_floor",(dx,0,-.05),".15 .24 .32 1",size="12.08 12.08 0.10",collision=True)
        for i,sgn in enumerate((-1,1)):
            solid(link,f"{name}_edge_x{i}",(dx+6.05*sgn,0,1.25),".27 .35 .46 1",size=".1 12 2.5",collision=True)
            solid(link,f"{name}_edge_y{i}",(dx,6.05*sgn,1.25),".27 .35 .46 1",size="12 .1 2.5",collision=True)
        for i,(x,y,r) in enumerate(layout["obstacles"]):
            solid(link,f"{name}_post{i}",(x+dx,y,1.25),".97 .49 .14 1",radius=r,height=2.5,collision=True)
        x,y=layout["goal"]
        solid(link,name+"_goal",(x+dx,y,.012),".07 .95 .38 1",radius=.35,height=.02)
        solid(link,name+"_key",(dx,-4.85,.013),COLOURS[name],size="5 .13 .02")
        w.append(make_vehicle(name,layout,dx))
    E.indent(sdf)
    E.ElementTree(sdf).write(path,encoding="utf-8",xml_declaration=True)
