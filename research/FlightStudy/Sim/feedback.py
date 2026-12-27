"""Fixed, guest-only ROS 2 verification of one local PX4 SITL instance."""
import csv
import json
import math
import os
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parent
OUT=HERE/"capture"
PLATFORM=(HERE/"qingyun2.json").is_file()
MODEL="wia_qingyun2" if PLATFORM else "wia_link_x500"
pid=int(sys.argv[1])
env=Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
ns=os.environ.get("PX4_UXRCE_DDS_NS","")
if (not ns.startswith("wia_sitl_") or not ns[9:].isdigit() or
    Path(f"/proc/{pid}/exe").resolve()!=Path("/home/uav/uav_project/src/PX4-Autopilot/build/px4_sitl_default/bin/px4").resolve()
    or Path(f"/proc/{pid}/cwd").resolve()!=(HERE/"px4-work").resolve()
    or not HERE.is_relative_to(Path("/home/uav/uav-nav-runtime"))
    or b"linux,dummy-virt" not in Path("/sys/firmware/devicetree/base/compatible").read_bytes()
    or any(x.encode() not in env for x in ("PX4_UXRCE_DDS_NS="+ns,"PX4_SIM_MODEL=gz_x500","PX4_GZ_WORLD=wia_link",
                                           "PX4_GZ_MODEL_NAME="+MODEL,"GZ_IP=127.0.0.1","ROS_DOMAIN_ID=76"))):
    raise SystemExit("Local simulation identity check failed")

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLocalPosition,VehicleStatus,VehicleLandDetected,VehicleCommand,VehicleCommandAck
from px4_msgs.msg import OffboardControlMode,TrajectorySetpoint,BatteryStatus
import ctypes
from pymavlink import mavutil

# The local telemetry monitor only reports its presence. Commands use ROS 2.
gcs=mavutil.mavlink_connection("udpin:127.0.0.1:14550",source_system=250,source_component=190)
last_gcs=0.
pose=None
rclpy.init()
node=Node("wia_obstacle_sitl")
prefix="/"+ns+"/fmu/"
latest={}
received_at={}
events=[]
acked=set()
steps=[]

import frozen
from controller import Tracker
if PLATFORM:
    from platform_model import LIMIT,coverage
    from sensor_link import PlatformTracker,Sensor
    Tracker=PlatformTracker
else:
    LIMIT=5.8
import xml.etree.ElementTree as ET
options=json.loads((HERE/"case.json").read_bytes())
method=options["method"]
world=frozen.load_layouts()[options["layout"]]
if method not in ("APF","PPO","PPO-v1"): raise ValueError("Invalid simulator case")
# Cache the frozen actor and scan kernels on the ground. JSON decoding can
# consume 250-300 ms of wall time under emulation. Warm a throwaway Tracker
# before making any request, then start every flight with a clean tracker.
preflight_start=time.monotonic()
for warm in range(3):
    obs=([1.]*36+[.4,0.,0.,0.]+[1.]*36 if PLATFORM else frozen.observation(world,world["start"],(0.,0.)))
    Tracker().step(method,obs,world["start"],.1)
print("Policy self-test before preflight",method,round(time.monotonic()-preflight_start,4),"wall seconds",flush=True)
tracker=Tracker()
collisions=ET.parse(OUT/"world.sdf").findall("world/model[@name='arenas']/link/collision")
reader=ctypes.CDLL(str(HERE.parents[1]/"observe.so"))
reader.observe.argtypes=[ctypes.c_char_p]
reader.observe.restype=ctypes.c_int
reader.snapshot.argtypes=[ctypes.POINTER(ctypes.c_double)]
reader.snapshot.restype=None
reader.finish_observer.restype=None
if reader.observe(" ".join(c.get("name") for c in collisions).encode())!=1:raise RuntimeError("Observer unavailable")
snapshot=(ctypes.c_double*6)()
lidar=Sensor(reader,OUT) if PLATFORM else None
batteries=[]
out=(OUT/"trace.csv").open("w",newline="",buffering=1)
csvout=csv.writer(out)
csvout.writerow("wall_s sim_s phase px4_us north east down cmd_n cmd_e cmd_d gz_x gz_y gz_z nav_state armed landed xy_valid z_valid touch_age_sim_s touch_age_wall_s vx vy vz ff_e ff_n nav_s decision battery_age voltage remaining battery_warning failsafe".split())
decisions=(OUT/"decisions.jsonl").open("w",buffering=1)
t0=time.monotonic()
def log(kind,**kw):
    e=dict(wall_s=round(time.monotonic()-t0,3),sim_s=None if pose is None else round(pose[0],4),event=kind)
    e.update(kw)
    events.append(e)
    with (OUT/"events.jsonl").open("a") as f:
        print(json.dumps(e,allow_nan=False),file=f)
    print(e,flush=True)

def received(key,m):
    latest[key]=(m,time.monotonic())
    if pose is not None:
        received_at[key]=pose[0]
    if key=="power":
        batteries.append((round(pose[0],6) if pose else -1, m.timestamp, int(m.connected), m.voltage_v,
                          m.remaining, m.warning, m.faults))
    if key=="ack":
        log("ack",command=int(m.command),result=int(m.result))
        if m.result==0 and any(x["event"]=="request" and x["command"]==m.command for x in events): acked.add(int(m.command))

for name,typ,key in [("battery_status_v1",BatteryStatus,"power"),("vehicle_status_v1",VehicleStatus,"status"),("vehicle_local_position_v1",VehicleLocalPosition,"est"),
                     ("vehicle_land_detected",VehicleLandDetected,"touch"),("vehicle_command_ack",VehicleCommandAck,"ack")]:
    node.create_subscription(typ,prefix+"out/"+name,lambda m,key=key:received(key,m),qos_profile_sensor_data)
pub=[node.create_publisher(typ,prefix+"in/"+tail,10) for typ,tail in [
    (OffboardControlMode,"offboard_control_mode"),(TrajectorySetpoint,"trajectory_setpoint"),(VehicleCommand,"vehicle_command")]]
def send(cmd,*vals):
    if not Path(f"/proc/{pid}/exe").exists(): raise RuntimeError("SITL exited")
    c=VehicleCommand()
    c.timestamp=time.time_ns()//1000
    c.command=cmd
    for i,v in enumerate(vals,1): setattr(c,"param"+str(i),float(v))
    c.target_system=int(latest["status"][0].system_id)
    c.target_component=1
    c.source_system=242
    c.source_component=191
    c.from_external=True
    pub[2].publish(c)
    log("request",command=int(cmd))

def publish(target,ff):
    c=OffboardControlMode()
    c.timestamp=time.time_ns()//1000
    c.position=True
    p=TrajectorySetpoint()
    p.timestamp=c.timestamp
    p.position=list(map(float,target))
    p.velocity=[float(ff[1]),float(ff[0]),0.]
    p.acceleration=[float("nan")]*3
    p.jerk=[float("nan")]*3
    p.yaw=p.yawspeed=float("nan")
    pub[0].publish(c)
    pub[1].publish(p)

MODE=VehicleCommand.VEHICLE_CMD_DO_SET_MODE
ARM=VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
LAND=VehicleCommand.VEHICLE_CMD_NAV_LAND
phase="ready"
origin=goal=zero=None
last_sent=last_status=last_command=0.
first=settled=None
landing_start=tipped_since=None
count=0
ff=(0.,0.)
trial_start=nav_start=last_decision=None
outcome=None
decision=0
violations=[]
try:
    while rclpy.ok():
        reader.snapshot(snapshot)
        if snapshot[0]>=0:pose=tuple(snapshot[:5])
        rclpy.spin_once(node,timeout_sec=.008)
        # A low-rate status sample can sit behind high-rate callbacks on QEMU.
        # Drain queued callbacks before deciding freshness. Never relax the age limit.
        if pose and pose[0]-received_at.get("power",-100.)>1.2:
            for _ in range(6): rclpy.spin_once(node,timeout_sec=0.0)
        now=time.monotonic()
        if now-t0>435: raise RuntimeError("SITL timeout in "+phase)
        if now-last_gcs>.55:
            for _ in range(50):
                if not gcs.recv_match(blocking=False): break
            gcs.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0)
            last_gcs=now
        if now-last_sent<.035: continue
        last_sent=now
        # In QEMU a second of simulation can span several host seconds.
        # Check low-rate events on the same Gazebo clock as the flight.
        # Keep real-time watchdogs for a stopped world or lost publisher.
        g=pose
        # End only this isolated world if the simulated model tunnels through
        # a solid. Check Gazebo's pose even during landing or a ROS delay.
        if g is not None and (not all(map(math.isfinite,g[1:4])) or
                              max(abs(g[1]),abs(g[2]))>6.0 or not -.2<=g[3]<=3.8):
            log("unrecovered_stop",reason="outside_arena",phase=phase)
            raise RuntimeError("Simulation stopped at the arena boundary")
        missing=[k for k in ("status","est","touch") if k not in latest or k not in received_at]
        if g is None or now-g[4]>3.0:
            missing.append("pose")
        elif not missing:
            for key in ("status","est","touch"):
                wall_limit=3.0 if key=="est" else 12.0
                if now-latest[key][1]>wall_limit or not 0<=g[0]-received_at[key]<=3.0:
                    missing.append(key)
        if now-last_status>6.0:
            s=latest.get("status",(None,))[0]
            print("Progress",phase,"missing",missing,"subscriptions",[p.get_subscription_count() for p in pub],
                  "preflight",getattr(s,"pre_flight_checks_pass",None),"sim",None if not pose else round(pose[0],2),
                  "xyzd",None if not pose else [round(x,2) for x in pose[1:4]],flush=True)
            last_status=now
        if missing:
            # A loaded emulator may delay the next low-rate landing report.
            # Wait without sending or recording anything. Only fresh, complete
            # feedback may confirm a touchdown and a subsequent disarm.
            if (phase=="land" and LAND in acked and missing==["touch"]
                    and "touch" in latest and now-latest["touch"][1]<12.0):
                continue
            if phase!="ready": raise RuntimeError("Stale feedback "+str(missing))
            continue
        s,e,touch=[latest[k][0] for k in ("status","est","touch")]
        t=g[0]
        power=latest.get("power",(None,))[0]
        age=t-received_at.get("power",-100.)
        battery_ok=(power is not None and power.connected and power.warning==0 and power.faults==0 and
                    0.0<=age<2.5 and math.isfinite(power.voltage_v) and power.voltage_v>0)
        armed=s.arming_state==VehicleStatus.ARMING_STATE_ARMED
        off=s.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD
        vel=(e.vx,e.vy,e.vz)
        current=(e.x,e.y,e.z)
        if phase=="ready":
            if armed: raise RuntimeError("Unexpected armed state")
            if not (e.xy_valid and e.z_valid and touch.landed and all(map(math.isfinite,current))
                    and all(p.get_subscription_count()==1 for p in pub)): continue
            if not battery_ok or len(batteries)<5 or not s.pre_flight_checks_pass: continue
            origin=current
            zero=g[1:4]
            goal=origin
            phase="stream"
            first=t
            log("ready",ned=origin,world=zero)
        if not (e.xy_valid and e.z_valid and all(map(math.isfinite,current))) and phase!="land":
            raise RuntimeError("Invalid position feedback")

        if not battery_ok and not violations:
            log("invalid_power",age=age)
            violations.append("battery status")
        if violations and phase!="land":
            if not armed: raise RuntimeError("Power telemetry lost before flight")
            if not outcome: outcome="invalid"
            phase="land"
            send(LAND)
            last_command=now
        reference_t=-1. if nav_start is None else t-nav_start
        if phase=="nav":
            elapsed=t-nav_start
            xy=g[1:3]
            altitude=g[3]-zero[2]
            crossed=snapshot[5]>=nav_start
            if crossed or abs(xy[0])>=LIMIT or abs(xy[1])>=LIMIT or altitude<.8:
                outcome="collision"
            elif elapsed <=24 and math.dist(xy,world["goal"])<=.35 and altitude>1.:
                outcome="success"
            elif elapsed>=24.:
                outcome="timeout"
            if outcome:
                log("terminal",outcome=outcome,nav_s=elapsed,xy=xy)
                ff=(0.,0.)
                goal=(e.x,e.y,origin[2]-1.5)
            elif elapsed>=decision*.1-1e-7:
                dt=t-last_decision if decision else .1
                if dt>.25: raise RuntimeError(f"Missed simulation updates ({dt:.3f} s after {decision} decisions)")
                # Simulated angular ranges use the physical position. Relative
                # goal and horizontal velocity use the PX4 estimate in ENU.
                est=(world["start"][0]+e.y-origin[1],world["start"][1]+e.x-origin[0])
                if PLATFORM:
                    sectors,exposure=lidar.read(t,decision)
                    obs=sectors+[0.,0.,e.vy,e.vx]+coverage(exposure["missing"])
                else:
                    obs=frozen.observation(world,xy,(e.vy,e.vx))
                obs[36:38]=[(target-pos)/12. for target,pos in zip(world["goal"],est)]
                begin=time.perf_counter_ns()
                raw,ff,ref,guard=tracker.step(method,obs,est,dt)
                us=(time.perf_counter_ns()-begin)*.001
                goal=(origin[0]+ref[1]-world["start"][1],origin[1]+ref[0]-world["start"][0],origin[2]-1.5)
                decision+=1
                last_decision=t
                rec=dict(i=decision,t=t,nav_s=elapsed,dt=dt,est=est,px4_us=int(e.timestamp),xyz=g[1:4],
                         obs=obs,raw=raw,ff=ff,guard=guard,target_ned=goal,policy_us=us)
                if PLATFORM:rec["lidar"]=exposure
                print(json.dumps(rec,allow_nan=False,separators=(",",":")),file=decisions)
        if phase!="land": publish(goal,ff)
        count+=1
        csvout.writerow([round(now-t0,5),round(t,6),phase,e.timestamp,*current,*goal,*g[1:4],
                    s.nav_state,int(armed),int(touch.landed),int(e.xy_valid),int(e.z_valid),
                    round(t-received_at["touch"],6),round(now-latest["touch"][1],6),*vel,*ff,
                    round(reference_t,6),decision,age,power.voltage_v,power.remaining,power.warning,int(s.failsafe)])
        if phase=="stream" and t-first>3. and count>30:
            if not off:
                if now-last_command>3.0:
                    send(MODE,1.,6.)
                    last_command=now
            elif armed:
                goal=(origin[0],origin[1],origin[2]-1.5)
                phase="climb"
                first=t
                log("offboard_armed",target=goal)
            elif s.pre_flight_checks_pass and now-last_command>2.:
                send(ARM,1.)
                last_command=now
        elif phase in ("climb","nav","brake"):
            if not off or not armed or s.failsafe:
                raise RuntimeError("Lost Offboard, arm or valid state")
            if phase=="climb":
                if t-first>26.: raise RuntimeError("Climb timeout")
                if (math.dist(current,goal)<.16 and math.hypot(*vel)<.19 and not touch.landed
                        and abs(g[3]-zero[2]-1.5)<.2 and math.dist(world["start"],g[1:3])<.25):
                    if settled is None: settled=t
                else: settled=None
                if settled is not None and t-settled>=.75:
                    phase="nav"
                    nav_start=t
                    log("navigation",method=method,layout=world["id"],xy=g[1:3])
            elif phase=="nav" and outcome:
                phase="brake"
                first=t
            elif phase=="brake" and t-first>(.15 if outcome=="collision" else 1.6):
                phase="land"
                send(LAND)
                last_command=now
        elif phase=="land":
            if landing_start is None: landing_start=t
            if off and armed and now-last_command>2.:
                send(LAND)
                last_command=now
            if touch.landed and not armed and abs(g[3]-zero[2])<.12:
                log("landed_disarmed",altitude_m=g[3])
                if not {MODE,ARM,LAND}<=acked: raise RuntimeError("Missing command ACK "+str(acked))
                result=dict(layout=world["id"],method=method,outcome=outcome,violations=violations,
                    accepted_commands=sorted(acked),samples=count,decisions=decision,
                    landed=True,disarmed=True,final_z_m=g[3],start_z_m=zero[2],
                    wall_elapsed_s=round(now-t0,3))
                (OUT/"result.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
                break
            # An overturned model cannot return to its launch height after
            # disarming. Keep evidence for the independent contact audit.
            if outcome=="collision" and touch.landed and not armed and LAND in acked:
                if tipped_since is None: tipped_since=t
                if t-tipped_since>=3.0:
                    log("recovery_stopped",reason="tipped",altitude_m=g[3])
                    raise RuntimeError("Recovery stopped after disarmed impact")
            else:
                tipped_since=None
            if t-landing_start>=18.0:
                log("unrecovered_stop",reason="landing_deadline",phase=phase)
                raise RuntimeError("Landing incomplete after 18 simulation seconds")
finally:
    out.close()
    decisions.close()
    node.destroy_node()
    rclpy.shutdown()
    reader.finish_observer()
    with (OUT/"battery.csv").open("w",newline="") as fp:
        w=csv.writer(fp)
        w.writerow(["sim_s","px4_us","connected","voltage","remaining","warning","faults"])
        w.writerows(batteries)
