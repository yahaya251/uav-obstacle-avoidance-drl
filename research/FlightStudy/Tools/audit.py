"""Reconstruct every accepted decision from the observed state and frozen policy."""
from pathlib import Path
import sys,csv,math,hashlib,json,gzip,itertools,statistics,os,xml.etree.ElementTree as ET,tarfile
HERE=Path(__file__).resolve().parent
STUDY=HERE.parent
ROOT=STUDY.parents[1]
CROSS=STUDY.parent/"CrossSim"
sys.path[:0]=[str(STUDY/"Sim"),str(STUDY/"Policy"),str(CROSS/"Policy"),str(ROOT/"isaac_lab")]
import controller,frozen,approach
import numpy as np
from escape_protocol import counts,exit_plane,exited
from select_model import validate
read=lambda p:json.loads(p.read_bytes())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
ORDER=["open-50000","single_obstacle-50001","corridor-50003","staggered-50012","u_trap-50004","u_trap-50009"]
BANK=frozen.load_layouts()
def require(ok,msg):
    if not ok:raise ValueError(msg)
def near(x,y,eps=1e-6):
    return len(x)==len(y) and all(math.isclose(a,b,rel_tol=0,abs_tol=eps) for a,b in zip(x,y))
def numerical(p):
    with p.open(newline="") as fp:
        rows=[{k:v if k=="phase" else float(v) for k,v in r.items()} for r in csv.DictReader(fp)]
    require(all(math.isfinite(v) for row in rows for k,v in row.items() if k!="phase"),"Missing or nonfinite telemetry")
    return rows
def clearance(layout,x,y):
    return min([6.-abs(x),6.-abs(y)]+[math.hypot(x-u,y-v)-r for u,v,r in layout["obstacles"]])-.2
def paths(panel):
    return sum(math.dist(a[:2],b[:2]) for a,b in zip(panel,panel[1:]))

def check_recorder(c,power,nav):
    """Check the unmodified on-board log separately from the ROS 2 subscriber."""
    import read_power
    from pyulog import ULog
    path=c/power["ulog"]
    require(path.parent==c and path.suffix==".ulg" and sha(path)==power["sha256"],"ULog hash")
    require(read_power.read_ulg(path)==power,"PX4 battery recomputation mismatch")
    lg=ULog(str(path),message_name_filter_list=["vehicle_status","trajectory_setpoint","vehicle_command_ack"])
    get=lambda k:lg.get_dataset(k).data
    status=get("vehicle_status")
    ack=get("vehicle_command_ack")
    values=list(zip(map(int,ack["command"]),map(int,ack["result"])))
    require(all((x,0) in values for x in (176,400,21)),"Command not acknowledged by the flight stack")
    q=get("trajectory_setpoint")
    i=np.searchsorted(status["timestamp"],q["timestamp"],side="right")-1
    emitted=np.array([[r[k] for k in ("cmd_n","cmd_e","cmd_d","ff_n","ff_e")] for r in nav])
    recorded=np.array([q[k] for k in ("position[0]","position[1]","position[2]","velocity[0]","velocity[1]")]).T
    move=(i>=0)&(status["nav_state"][i]==14)&(status["arming_state"][i]==2)&(np.linalg.norm(recorded[:,3:],axis=1)>1e-5)
    actual=recorded[move]
    # The logger samples more slowly than DDS. Every retained moving reference
    # must be a value sent to this aircraft, in nondecreasing transmission order.
    require(len(actual)>=8,"Not enough recorded moving references")
    start=0
    for point in actual:
        hits=np.flatnonzero(np.all(np.abs(emitted[start:]-point)<1e-5,axis=1))
        require(len(hits)>0,"PX4 received a reference not in the ordered ROS 2 trace")
        start+=int(hits[0])
    return len(actual)

def impact_candidate(folder):
    c=folder/"capture"
    if not (c/"events.jsonl").is_file():return False
    events=list(map(json.loads,(c/"events.jsonl").read_bytes().splitlines()))
    return any(e["event"]=="terminal" and e["outcome"]=="collision" for e in events)

def verify_post_contact_stop(stop,term,rows,poses,log):
    """Preserve a measured collision, never award a completed integration."""
    require(stop["phase"]=="land" and stop["sim_s"]>term["sim_s"] and
            term["outcome"]=="collision" and rows[-1]["phase"]=="land","Stop before terminal contact")
    require(abs(stop["sim_s"]-rows[-1]["sim_s"])<.25,"Missing stop samples")
    if stop["reason"]=="outside_arena":
        require("Simulation stopped at the arena boundary" in log and any(
            abs(p["sim_s"]-stop["sim_s"])<.0001 and
            (max(abs(p["x"]),abs(p["y"]))>6. or not -.2<=p["z"]<=3.8)
            for p in poses),"No measured post-contact excursion")
    else:
        begin=next(r["sim_s"] for r in rows if r["phase"]=="land")
        require(stop["reason"]=="landing_deadline" and "Landing incomplete after 18 simulation seconds" in log
                and 17.999<=stop["sim_s"]-begin<18.25,"Unconfirmed simulator stop")

def inspect(folder,base,*,regression=False):
    c=folder/"capture"
    cfg=read(c/"session.json")
    job=read(folder/"case.json")
    m,key=job["method"],job["layout"]
    if regression:
        sys.path.insert(0,str(STUDY.parent/"Platform"))
        from regression_geometry import bank,payload
        layout=bank()[key]
    else:
        layout=BANK[key]
    status=read(folder/"status.json")
    require(status["name"]==folder.name and status["power"]==0,"Flight archive mismatch")
    impact=not status["accepted"]
    events=[json.loads(s) for s in (c/"events.jsonl").read_bytes().splitlines()]
    stopped=events[-1]["event"]=="unrecovered_stop"
    require(not stopped or (impact and status["simulation"]!=0),"Stop reported as completed")
    if impact:
        require(impact_candidate(folder) and not (c/"result.json").exists(),"Unclassified rejection")
        feedback_log=(c/"feedback.log").read_text(errors="replace")
        tipped="Recovery stopped after disarmed impact" in feedback_log
        require(stopped or tipped or "SITL timeout in land" in feedback_log,"Unexpected failure")
        result=None
    else:
        require(status["simulation"]==0,"Invalid simulation")
        result=read(c/"result.json")
    power=read(c/"power.json")
    controller.HERE=base
    controller.actor.cache_clear()
    platform="platform" in cfg
    model="wia_link_x500"
    limit,radius=5.8,.2
    if platform:
        sys.path.insert(0,str(STUDY.parent/"Platform"))
        import validate_platform as proof
        from sensor_link import PlatformTracker
        model,limit,radius=proof.MODEL,proof.pm.LIMIT,proof.pm.RADIUS
    require(cfg["type"]=="simulation-only" and cfg["model"]==model and
        cfg["world"]=="wia_link" and cfg["case"]==job and cfg["ros_domain"]==76,"Wrong session")
    require(folder.name==key+"+"+m,"Case mismatch")
    if result is not None:
        require(result["method"]==m and result["layout"]==key,"Method mismatch")
        require(not result["violations"] and result["landed"] and result["disarmed"],"Unaccepted job")
    with tarfile.open(folder.parent/"input.tar.gz") as bundle:
        for name,h in cfg["files"].items():
            if name=="world.sdf":require(sha(c/name)==h,"Changed arena")
            elif name=="case.json":require(sha(folder/name)==h,"Changed case")
            else:
                data=bundle.extractfile(name).read()
                if name=="start.sh":data=data.replace(b"\r\n",b"\n")
                require(hashlib.sha256(data).hexdigest()==h,"Input mismatch "+name)
    required=[CROSS/"Policy"/k for k in ("layouts.json","frozen.py","actor.json")]+[STUDY/"Sim"/"controller.py"]
    if regression:
        require(platform,"Unexpected regression profile")
        inputs=payload()
        for name,raw in inputs.items():
            require(cfg["files"][name]==hashlib.sha256(raw).hexdigest(),"Regression input mismatch "+name)
        required=[path for path in required if path.name not in inputs]
    profile="qingyun2" if platform else "guidance" if "detour.py" in cfg["files"] else "transfer" if "approach.py" in cfg["files"] else "registered"
    if platform:required.extend(proof.inputs(STUDY,CROSS))
    require((m=="APF-VG")==(profile=="guidance"),"Unexpected virtual-goal controller")
    if profile=="guidance":
        sys.path.insert(0,str(STUDY/"Guidance"))
        import detour,prepare
        require(read(folder.parent/"variant.json")==prepare.plan(),"Changed guidance settings")
        required.extend([STUDY/"Sim/approach.py",STUDY/"Guidance/detour.py"])
        for n,raw in prepare.inputs().items():
            if n!="batch.py":require(hashlib.sha256(raw).hexdigest()==cfg["files"][n],"Unexpected guest code "+n)
    if profile=="transfer":
        required.append(STUDY/"Sim/approach.py")
        feedback=(STUDY/"Sim/feedback.py").read_bytes().replace(b"from controller import Tracker",b"from approach import Tracker")
        require(hashlib.sha256(feedback).hexdigest()==cfg["files"]["feedback.py"],"Non-matched transfer code")
    if m=="PPO":required += [base/"actor_v2.json",base/"winner.json"]
    for p in required:require(cfg["files"][p.name]==sha(p),"Controller input changed "+p.name)
    world=ET.parse(c/"world.sdf").find("world")
    if platform:
        proof.check_world(world,layout)
        proof.check_stack(c,cfg,power)
    else:
        require(world.find("include/uri").text=="model://x500" and
           near(list(map(float,world.find("include/pose").text.split()))[:2],layout["start"]),"Wrong simulated spawn")
    obstacles=world.findall("model[@name='arenas']/link/collision")
    posts=[x for x in obstacles if x.get("name").startswith("post")]
    require(len(posts)==len(layout["obstacles"]) and len(obstacles)==len(posts)+5,"Incorrect arena")
    walls={item.get("name"):item for item in obstacles if item.get("name").startswith("edge_")}
    bounded=world.findtext("model[@name='arenas']/link/collision[@name='floor']/geometry/box/size")=="20 20 2"
    if bounded:
        for axis in ("x","y"):
            for i,sign in enumerate((-1,1)):
                wall=walls[f"edge_{axis}{i}"]
                pos=list(map(float,wall.findtext("pose").split()))
                size=list(map(float,wall.findtext("geometry/box/size").split()))
                require(near(pos,([7*sign,0] if axis=="x" else [0,7*sign])+[4.5,0,0,0]) and
                        near(size,[2,16,10] if axis=="x" else [16,2,10]),"Wrong containment wall")
    for obj,row in zip(posts,layout["obstacles"]):
        require(near(list(map(float,obj.findtext("pose").split()))[:2]+[float(obj.findtext("geometry/cylinder/radius"))],row),"Obstacle discrepancy")
    log=(c/"px4.log").read_text(errors="replace")
    require("Takeoff detected" in log,"PX4 takeoff missing")
    if not stopped:
        require("Landing detected" in log and "Disarmed by landing" in log,"PX4 state incomplete")
    require("battery unhealthy" not in log.lower() and power["passed"] and not power["battery_messages"]
            and power["parameters"]["SIM_BAT_ENABLE"]==1 and not power["battery_health_flag_s"]
            and power["longest_gap_s"]<=1.5 and power["updates"]>10,"Battery evidence")
    def event(name):return next(e for e in events if e["event"]==name)
    start=event("navigation")["sim_s"]
    term=event("terminal")
    armed=event("offboard_armed")["sim_s"]
    if not impact:require(event("landed_disarmed")==events[-1],"Did not disarm")
    require(not any(ev["event"]=="invalid_power" for ev in events),"Power history failed")
    confirm=[]
    for cmd in (176,400,21):
        i=next(i for i,e in enumerate(events) if e["event"]=="request" and e["command"]==cmd)
        j=next(j for j,e in enumerate(events) if j>i and e["event"]=="ack" and e["command"]==cmd and e["result"]==0)
        confirm.append(j)
    require(confirm==sorted(confirm) and len(set(confirm))==3,"ACK order")
    rows=numerical(c/"trace.csv")
    if bounded:
        require(all(max(abs(r["gz_x"]),abs(r["gz_y"]))<=6 and -.2<=r["gz_z"]<=3.8 for r in rows),"Outside arena")
    require(len(rows)>80 and (impact or result["samples"]==len(rows)),"Sample count")
    require([k for k,_ in itertools.groupby(rows,key=lambda r:r["phase"])]==["stream","climb","nav","brake","land"],"Missing stages")
    require(all(a["wall_s"]<b["wall_s"] and a["sim_s"]<=b["sim_s"] for a,b in zip(rows,rows[1:])),"Video time")
    require(rows[0]["armed"]==0,"Armed at start")
    residual=touchdown=None
    if stopped:
        require(bounded and "observe.cc" in cfg["files"] and events[confirm[-1]]["sim_s"]<=events[-1]["sim_s"],
                "Unverified simulation stop")
    else:
        require(rows[-1]["armed"]==0 and rows[-1]["landed"]==1,"Missing landed or disarmed state")
        residual=abs(rows[-1]["gz_z"]-rows[0]["gz_z"])
        touchdown=next(r["sim_s"] for r in rows if r["phase"]=="land" and r["armed"]==0 and r["landed"])
    if not impact:require(residual<.12,"Landing")
    elif not stopped:
        require(residual>=.12 and "Attitude failure" in log and "Disarmed by landing" in log,"No evidence of abnormal landing")
        require(all(r["armed"]==0 for r in rows if r["sim_s"]>touchdown),"Rearm after touchdown")
        if tipped:
            require(events[-1]["event"]=="recovery_stopped" and events[-1]["reason"]=="tipped" and
                    rows[-1]["sim_s"]-touchdown>=2.999 and abs(events[-1]["sim_s"]-rows[-1]["sim_s"])<.001,
                    "Incomplete post-impact evidence")
    nav=[r for r in rows if r["phase"]=="nav"]
    require(all(r["armed"]==1 and r["nav_state"]==14 and r["landed"]==0 and r["xy_valid"]==r["z_valid"]==1 and
            r["failsafe"]==0 for r in nav),"Offboard feedback")
    require(len(set(r["px4_us"] for r in nav))>40 and len(set(r["sim_s"] for r in nav))>40,"No independent updates")
    require(all(0<=r["battery_age"]<2.5 and r["voltage"]>0 and r["battery_warning"]==0 for r in rows),"Invalid DDS power")
    pose_gap=None
    clock_offset=abs(armed-power["armed_first_s"])
    if "observe.cc" in cfg["files"]:
        poses=numerical(c/"poses.csv")
        lookup={round(p["sim_s"],6):(p["x"],p["y"],p["z"]) for p in poses}
        require(len(lookup)==len(poses)>200,"Missing pose samples")
        for rec in rows:
            require(near(lookup.get(rec["sim_s"],()),[rec["gz_x"],rec["gz_y"],rec["gz_z"]],1e-6),"Position without raw pose")
        diffs=[b["sim_s"]-a["sim_s"] for a,b in zip(poses,poses[1:]) if start<=a["sim_s"]<=nav[-1]["sim_s"]]
        require(bool(diffs) and min(diffs)>0 and max(diffs)<.25,"Native pose continuity")
        pose_gap=max(diffs)
        require(clock_offset<.6,"Arming timestamps out of sync")
    flight_refs=check_recorder(c,power,nav)
    bat=numerical(c/"battery.csv")
    require(len(bat)>10 and all(r["warning"]==r["faults"]==0 and r["connected"] for r in bat if r["sim_s"]>armed),"Battery samples")
    with (c/"contacts.csv").open() as fp:
        hits=[(r["sensor"],float(r["sim_s"]),r["a"],r["b"]) for r in csv.DictReader(fp) if model in (r["a"]+r["b"])]
    require(any(s=="floor" and t<armed for s,t,*_ in hits) and any(s=="floor" and t>nav[-1]["sim_s"] for s,t,*_ in hits),"Missing positive floor check")
    physical=[h for h in hits if start<=h[1]<=nav[-1]["sim_s"]]
    # Contact and pose callbacks are independent. A collision event can latch
    # before the corresponding pose reaches the observer. Match only the next
    # native pose (at most one 8 ms sample), before the first braking sample.
    # Keep the actual contact time and never convert a failed run to success.
    alignment={}
    if not physical and term["outcome"]=="collision" and pose_gap is not None:
        last_nav=nav[-1]["sim_s"]
        following=next((p["sim_s"] for p in poses if p["sim_s"]>last_nav+1e-6),None)
        brake=next(r["sim_s"] for r in rows if r["phase"]=="brake")
        if following is not None and following<=min(last_nav+.008,brake)+1e-6:
            physical=[h for h in hits if h[0].startswith(("post","edge")) and
                      abs(h[1]-following)<1e-6 and h[1]>last_nav]
            if physical:
                alignment["contact_pose_offset_s"]=round(physical[0][1]-last_nav,6)
    if impact:
        require(physical and any(h[0].startswith("post") or h[0].startswith("edge") for h in physical),"No native obstacle contact")
        if stopped:
            verify_post_contact_stop(events[-1],term,rows,poses,feedback_log)
            alignment.update(recovery_status=events[-1]["reason"],navigation_only=True)
        else:
            require(any(s=="floor" and t>touchdown for s,t,*_ in hits),"Missing post-disarm ground contact")
    x0=rows[0]
    tracker=PlatformTracker() if platform else detour.Tracker() if profile=="guidance" else approach.Tracker() if profile=="transfer" else controller.Tracker()
    decisions=[json.loads(line) for line in (c/"decisions.jsonl").read_bytes().splitlines()]
    require((impact or len(decisions)==result["decisions"]) and len(decisions)>10,"Missing actions")
    if platform:
        require(bounded and "observe.cc" in cfg["files"],"Required bounded world with native poses")
        alignment.update(proof.replay(c,layout,decisions,poses))
        alignment.update(platform_sha256=cfg["platform"],lidar_binary_sha256=cfg["lidar_binary_sha256"])
    maximum=0.
    previous=0
    for r in nav:
        k=int(r["decision"])
        require(k in (previous,previous+1) and k>0,"Sequence gap")
        if k==previous:continue
        rec=decisions[k-1]
        require(k==rec["i"] and rec["px4_us"]==r["px4_us"] and abs(rec["t"]-r["sim_s"])<1e-5,"Wrong decision tick")
        xy=r["gz_x"],r["gz_y"]
        est=(layout["start"][0]+r["east"]-x0["east"],layout["start"][1]+r["north"]-x0["north"])
        if platform:
            # The sector part is independently verified against each 3D exposure above.
            obs=rec["obs"][:36]+[0.,0.,r["vy"],r["vx"]]+proof.pm.coverage(rec["lidar"]["missing"])
            require(near(rec["xyz"],[r["gz_x"],r["gz_y"],r["gz_z"]]),"Controller pose")
        else:obs=frozen.observation(layout,xy,(r["vy"],r["vx"]))
        obs[36:38]=[(b-a)/12. for a,b in zip(est,layout["goal"])]
        require(near(obs,rec["obs"]) and near(est,rec["est"]),"Observation mismatch")
        dt=rec["t"]-decisions[k-2]["t"] if k>1 else .1
        require(abs(dt-rec["dt"])<1e-6 and 0.<=dt<=.25,"Missed control deadline")
        raw,v,ref,guard=tracker.step(m,obs,est,dt)
        maximum=max(maximum,math.dist(raw,rec["raw"]))
        require(near(raw,rec["raw"],1e-5) and near(v,(r["ff_e"],r["ff_n"]),1e-5) and guard==rec["guard"],"Policy mismatch")
        ned=(x0["north"]+ref[1]-layout["start"][1],x0["east"]+ref[0]-layout["start"][0],x0["down"]-1.5)
        require(near(ned,[r["cmd_n"],r["cmd_e"],r["cmd_d"]],1e-5) and math.hypot(*v)<=1.00001,"Command mismatch")
        previous=k
    require(previous==len(decisions),"Truncated decision stream")

    positions=[(r["gz_x"],r["gz_y"],r["gz_z"]-x0["gz_z"]) for r in nav]
    last=positions[-1]
    timing=nav[-1]["nav_s"]
    distances=[math.dist(xy[:2],layout["goal"]) for xy in positions]
    at=[i for i,q in enumerate(positions) if distances[i]<=.35 and q[2]>1.0 and nav[i]["nav_s"]<=24.]
    require(abs(term["nav_s"]-timing)<1e-5,"Clock mismatch")
    outcome="collision" if physical or min(p[2] for p in positions)<.8 or any(max(abs(x),abs(y))>=limit for x,y,_ in positions) else ("success" if at else "timeout")
    require(outcome==term["outcome"]==("collision" if impact else result["outcome"]),"Wrong terminal state")
    if outcome=="success":require(at[0]==len(nav)-1,"Wrong arrival clock")
    if outcome=="timeout":require(24.<=timing<=24.3,"Time horizon mismatch")
    plane=exit_plane(layout)
    crossed=next((i for i,point in enumerate(positions) if exited(plane,point[:2])),None) if plane else None
    exit_t=nav[crossed]["nav_s"] if crossed is not None else None
    points=[[round(r["sim_s"]-start,4),round(r["gz_x"],5),round(r["gz_y"],5),round(r["gz_z"]-x0["gz_z"],5),
             round(r["east"]-x0["east"]+layout["start"][0],5),round(r["north"]-x0["north"]+layout["start"][1],5),
             round(x0["down"]-r["down"],5),round(r["voltage"],4),r["phase"]] for r in rows]
    times=sorted(d["policy_us"] for d in decisions)
    return dict(**alignment,**({"retreat_steps":tracker.retreat_steps} if platform else {}),**({"redirects":tracker.redirects} if profile=="guidance" else {}),layout=key,method=m,profile=profile,projected=getattr(tracker,"projected",0),
        max_projection=getattr(tracker,"max_delta",0.),outcome=outcome,exit_s=exit_t,nav_s=timing,post_exit_s=timing-exit_t if exit_t else None,
        goal_m=distances[-1],path_m=paths(positions),displacement_m=math.dist(positions[0][:2],last[:2]),
        min_clearance_m=min(clearance(layout,*p[:2])-(radius-.2) for p in positions),contacts=len(physical),
        integration_pass=not impact,disarm_s=None if stopped else round(touchdown-start,6),landing_offset_m=residual,
        first_contact=list(physical[0]) if physical else None,
        contact_nav_s=round(physical[0][1]-start,5) if physical else None,
        floor_confirmed=True,acknowledgements=3,guard_steps=sum(d["guard"] for d in decisions),
        px4_moving_refs=flight_refs,rtf_cap=float(world.find("physics/real_time_factor").text),
        max_battery_age_s=max(r["battery_age"] for r in rows),max_decision_dt_s=max(d["dt"] for d in decisions),
        rows=len(rows),decision_count=len(decisions),max_replay_error=maximum,p95_policy_us=times[math.ceil(.95*len(times))-1],
        px4_updates=len(set(r["px4_us"] for r in nav)),power_count=power["updates"],
        pose_gap_s=pose_gap,arm_offset_s=clock_offset,observer=cfg.get("observer_binary_sha256"),
        pace=cfg.get("pace_binary_sha256"),stack={k:cfg["files"].get(k) for k in ("harness.py","feedback.py","start.sh","pace.cc","observe.cc","local.xml")},
        max_gap_s=power["longest_gap_s"],voltage=power["voltage_v"],firmware=cfg["firmware_sha256"],
        height_range=[min(z[2] for z in positions),max(z[2] for z in positions)],max_position_difference_m=max(
            math.dist(pt[1:4],pt[4:7]) for pt in points if pt[-1]=="nav"),
        end_s=points[-1][0],case_path=folder.relative_to(base).as_posix(),
        files={p.name:sha(p) for p in c.iterdir() if p.is_file()},trace=points)

def load_isaac(base):
    p=base/"isaac"
    manifest=read(p/"manifest.json")
    require(manifest["status"]=="completed" and manifest["model"]==read(base/"winner.json")["model_sha256"],"Isaac weights")
    for n,h in manifest["files"].items():require(sha(p/n)==h,"Isaac trace changed")
    with gzip.open(p/"episodes.json.gz") as f:rows=json.load(f)
    groups=read(p/"layouts.json")
    layouts={r["id"]:r for k,v in groups.items() for r in v}
    require(len(rows)==318 and len(layouts)==106 and {k:layouts[k] for k in ORDER}==BANK,"Isaac episode coverage")
    require({(r["layout_id"],r["controller"]) for r in rows}=={(k,m) for k in layouts for m in ["PPO","PPO-v1","APF"]},"Isaac duplicates")
    for r in rows:
        path=r["path"]
        layout=layouts[r["layout_id"]]
        require(len(path)==1+r["steps"] and near(layout["start"],path[0],.0001) and
                abs(paths(path)-r["path_length_m"])<.001,"Isaac path metrics")
        goal=math.dist(path[-1],layout["goal"])
        require(abs(goal-r["goal_distance_m"])<.0001 and r["success"]==(goal<=.35 and not r["collision"]) and
                (not r["timeout"] or r["steps"]==240),"Isaac outcome")
        require(sum(r[k] for k in ["success","timeout","collision"])==1,"Invalid Isaac label")
        plane=exit_plane(layout)
        exit_i=next((j for j,xy in enumerate(path) if exited(plane,xy)),None) if plane else None
        require(exit_i==r["exit_step"],"Exit discrepancy")
    return rows

def verify_selection(base,winner):
    if winner.get("scores") is None:
        from replay import verify_inputs
        verify_inputs(base)
        return
    require(validate(base)==winner["scores"] and winner["scores"][0]["seed"]==winner["seed"],"Winner mismatch")
    require(winner["trainer_adapter_sha256"]==sha(STUDY/"Policy/train.py") and winner["protocol_sha256"]==sha(STUDY/"Protocol.json"),"Protocol changed")
    require(sha(base/"actor_v2.json")==winner["actor_sha256"] and sha(base/f"seed{winner['seed']}/ppo.zip")==winner["model_sha256"],"Selected weights changed")

def split_results(base, episodes):
    """Recompute outcomes from validated traces, including the exported actor path."""
    manifest = read(base / "isaac/manifest.json")
    groups = read(base / "isaac/layouts.json")
    result = {}
    for method in ("APF", "PPO-v1", "PPO"):
        result[method] = {}
        for split, layouts in groups.items():
            rows = [r for r in episodes if r["controller"] == method and r["split"] == split]
            require(len(rows) == len(layouts) and {r["layout_id"] for r in rows} == {r["id"] for r in layouts},
                    "Incomplete Isaac controller / layout matrix")
            # Portable paths omit redundant family labels. Recover them from the verified layouts.
            families = {r["id"]: r["family"] for r in layouts}
            result[method][split] = counts([dict(r, family=families[r["layout_id"]]) for r in rows])
    if not manifest.get("replay") or "split_counts" in manifest:
        require(manifest.get("split_counts") == result, "Incorrect Isaac outcome counts")
    return result


def build(base,locations,transfer=False):
    index=base/"Transfer" if transfer else base
    winner=read(base/"winner.json")
    verify_selection(base,winner)
    expected={(k,m) for k in ORDER for m in ("PPO","APF")}|{(k,"PPO-v1") for k in ORDER[-2:]}
    sessions=[]
    for name in locations:
        path=base/name
        require(path.resolve().is_relative_to(base.resolve()),"Invalid record path")
        v=inspect(path,base)
        sessions.append(v)
        print(v["layout"],v["method"],v["outcome"],v["exit_s"],v["nav_s"],"contact rows",v["contacts"],flush=True)
    require(len(sessions)==14 and {(r["layout"],r["method"]) for r in sessions}==expected,"14 distinct records required")
    require(all(x["profile"]==("transfer" if transfer else "registered") for x in sessions),"Mixed approach filters")
    accepted=read(index/"accepted.json")
    incidents=read(index/"incidents.json")
    rejected=read(index/"rejected.json")
    require(accepted==[r["case_path"] for r in sessions if r["integration_pass"]],"Accepted record disagreement")
    require(incidents==[r["case_path"] for r in sessions if not r["integration_pass"]],"Incident record disagreement")
    require(set(incidents)<=set(rejected) and not set(accepted)&set(rejected),"Incorrect rejection record")
    require(len(set(r["firmware"] for r in sessions))==1,"Mixed PX4 versions")
    require(all(r["pace"] and r["observer"] and r["rtf_cap"]==.40 and r["stack"]==sessions[0]["stack"] for r in sessions),"Unmatched flight scheduling")
    for name in locations:
        require("WIA paced physics active" in (base/name/"capture/gazebo.log").read_text(errors="replace"),"Clock regulator absent")
    episodes=load_isaac(base)
    if transfer:
        main=read(base/"study.json")
        require(main["profile"]=="registered" and main["winner"]==winner,"Unmatched policies")
        ref=main["flights"][0]
        for r in sessions:
            require(r["firmware"]==ref["firmware"] and all(v==ref["stack"][k] for k,v in r["stack"].items() if k!="feedback.py"),"Unmatched simulator")
    return dict(verified=True,profile="transfer" if transfer else "registered",
        transfer_plan=sha(STUDY/"Transfer.json") if transfer else None,integration_pass=len(accepted),incidents=incidents,impact_review=sha(STUDY/"ImpactReview.json"),amendment=sha(STUDY/"Measurement.json"),frames="Gazebo ENU metres, times relative to navigation",layouts=[BANK[k] for k in ORDER],
        winner=winner,flights=sessions,isaac=[e for e in episodes if e["split"]=="paired"],
        splits=split_results(base, episodes))

if __name__=="__main__":
    b=Path(sys.argv[1]).resolve()
    if sys.argv[2]=="--case":
        v=inspect(b/sys.argv[3],b)
        del v["trace"],v["files"]
        print(v)
    else:
        transfer="--transfer" in sys.argv
        index=b/"Transfer" if transfer else b
        content=build(b,read(index/"observations.json"),transfer)
        dest=index/"study.json"
        if sys.argv[2]=="--check":
            require(read(dest)==content,"Reproduction mismatch")
        elif sys.argv[2]=="--build" and not dest.exists():
            dest.write_text(json.dumps(content,separators=(",",":"),allow_nan=False)+"\n",encoding="ascii")
        else:raise RuntimeError("Expected --check or a fresh --build")
        print("Verified 14 PX4 navigation records and 318 Isaac Lab episodes. Integration passes:",content["integration_pass"],"/14. Impacts with abnormal recovery:",len(content["incidents"]))
