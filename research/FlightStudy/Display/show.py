"""A Gazebo GUI for time-aligned PX4 flight records. This program publishes no setpoints."""
from pathlib import Path
import cairo,functools
import os,sys,subprocess as sp,json,time,math,xml.etree.ElementTree as ET,signal
HERE=Path(__file__).resolve().parent
os.chdir(HERE)
if not HERE.is_relative_to(Path("/home/uav/uav-nav-runtime")):
    raise RuntimeError("Use the project guest")
os.environ.update(GZ_IP="127.0.0.1",GZ_PARTITION="wia_recorded_%s"%os.getpid(),
        QT_QPA_PLATFORM="xcb",LIBGL_ALWAYS_SOFTWARE="1",LP_NUM_THREADS="2")
from screen import configure
from arena import solid,val,EXAMPLE
from gz.transport13 import Node
OFF=(-6.45,6.45)
NAMES=("APF","PPO")
def arena():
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
    board=ET.SubElement(w,"model",name="presentation")
    val(board,"static","true")
    link=ET.SubElement(board,"link",name="board")
    for i,x in enumerate(OFF):
        col=(".93 .29 .72 1",".03 .86 .97 1")[i]
        solid(link,"floor%d"%i,(x,0,-.05),".14 .225 .32 1",size="12.32 12.32 .10")
        # The inner faces mark the actual 12 m square. Use a cutaway on the
        # camera side so avoidance paths stay visible. All rails are visual only.
        wall=".20 .33 .46 1"
        rim=".53 .69 .79 1"
        for j,side in enumerate((-1,1)):
            edge=x+6.08*side
            solid(link,"side%d%d"%(i,j),(edge,0,.30),wall,size=".16 12 .60")
            solid(link,"rail%d%d"%(i,j),(edge,0,.62),rim,size=".16 12 .04")
        solid(link,"back%d"%i,(x,6.08,.30),wall,size="12.32 .16 .60")
        solid(link,"back_rail%d"%i,(x,6.08,.62),rim,size="12.32 .16 .04")
        solid(link,"front%d"%i,(x,-6.08,.08),wall,size="12.32 .16 .16")
        solid(link,"front_rail%d"%i,(x,-6.08,.18),col,size="12.32 .16 .04")
        for j in range(-5,6):
            solid(link,"tick%d_%d"%(i,j+5),(x+j,-5.55,.035),".45 .61 .69 1",size=".045 .19 .03")
    ET.ElementTree(sdf).write(HERE/"recorded.sdf",encoding="utf-8",xml_declaration=True)

@functools.lru_cache(maxsize=180)
def glyphs(label):
    # Ogre 1 does not render TEXT markers. Convert local Cairo glyph spans to
    # an ordinary triangle mesh, with no image assets or extra GUI dependency.
    txt=" ".join(label.upper().split())
    surface=cairo.ImageSurface(cairo.FORMAT_A8,1100,44)
    context=cairo.Context(surface)
    context.select_font_face("DejaVu Sans",cairo.FONT_SLANT_NORMAL,cairo.FONT_WEIGHT_BOLD)
    context.set_font_size(31)
    context.set_source_rgba(1,1,1,1)
    context.move_to(4,34);context.show_text(txt)
    surface.flush()
    width=min(1099,round(context.text_extents(txt).x_advance)+8)
    data=surface.get_data()
    stride=surface.get_stride()
    rects=[]
    last={}
    for y in range(43):
        active={}
        x=0
        while x<width:
            if data[y*stride+x]<100:
                x+=1
                continue
            start=x
            while x<width and data[y*stride+x]>=100:x+=1
            seg=(start,x)
            if seg in last:
                j=last[seg]
                rects[j][-1]=y+1
            else:
                j=len(rects)
                rects.append([start,x,y,y+1])
            active[seg]=j
        last=active
    return width,rects

def navigation_trace(record):
    """Keep the measured navigation interval, including its terminal pose."""
    points=[p for p in record["trace"] if p[-1]=="nav" and 0<=p[0]<=record["nav_s"]+.0001]
    if not points:
        raise ValueError("No navigation samples for "+record["layout"]+" "+record["method"])
    return points


def replay():
    data=json.loads((HERE/"pairs.json").read_bytes())
    count_layouts=len(data["layouts"])
    expected=9 if data["profile"]=="qingyun2" and data.get("runs",{}).get("regression") else 6
    if not data["verified"] or count_layouts!=expected or len(data["flights"])!=2*expected:
        raise ValueError("Only verified reports are supported")
    if expected==9 and [v["layout_seed"] for v in data["layouts"][6:]]!=[91000,91005,91020]:
        raise ValueError("Wrong regression rooms")
    arena()
    conf=configure(HERE)
    conf.write_text(conf.read_text().replace("0 -6.7 17.2 0 1.193","0 -7.3 17.8 0 1.18").replace("1560</width>","1770</width>").replace("900</height>","965</height>"))
    node=Node()
    def launch(*args, **kwargs):
        p=sp.Popen(list(map(str,args)),**kwargs)
        tasks.append(p)
        return p
    server=launch("gz","sim","-s","-r",HERE/"recorded.sdf")
    for _ in range(90):
        if server.poll() is not None:raise RuntimeError("Gazebo replay server stopped")
        if any("/world/recorded_px4" in t for t in node.topic_list()):break
        time.sleep(.5)
    else: raise RuntimeError("No Gazebo scene")
    gui=launch("gz","sim","-g","--render-engine","ogre","--gui-config",conf)
    for _ in range(210):
        if gui.poll() is not None:raise RuntimeError("No GUI")
        if "/marker" in node.service_list():break
        time.sleep(.5)
    else:raise RuntimeError("No GUI marker service")
    time.sleep(3)
    bridge=launch(HERE/"paint",stdin=sp.PIPE,text=True,bufsize=1)
    def emit(*values):
        if values[0]=="label":
            _,n,x,y,z,words=values
            width,rects=glyphs(words)
            y=7.38 if n==1 else -6.73
            scale=min(24./width,.035) if n==1 else min(11.45/width,.023)
            print("caption",n,x,y,z,width,scale,len(rects),*(p for rect in rects for p in rect),file=bridge.stdin,flush=True)
        else:print(*values,file=bridge.stdin,flush=True)
    if data["profile"]=="qingyun2":
        profile=data["vehicle"]
        air,laser,proxy=profile["airframe"],profile["lidar"],profile["proxy"]
        emit("vehicle",air["wheelbase_m"],*air["envelope_m"],proxy["rotor_radius_m"],proxy["rotor_z_m"],
             laser["sim_origin_body_m"][2],laser["housing_m"][0],laser["housing_m"][2],
             math.radians(laser["driver_rpy_deg"][2]),math.radians(laser["driver_rpy_deg"][1]))
    runs={(r["layout"],r["method"]):r for r in data["flights"]}
    extra=HERE.parent/"Transfer"/"pairs.json"
    groups=[(data,runs)]
    if extra.is_file():
        other=json.loads(extra.read_bytes())
        if not other["verified"] or other["profile"]!="transfer" or other["layouts"]!=data["layouts"] or len(other["flights"])!=12:
            raise RuntimeError("Wrong additional recording")
        groups.append((other,{(r["layout"],r["method"]):r for r in other["flights"]}))
    more=HERE.parent/"Guidance"/"pairs.json"
    if more.is_file():
        other=json.loads(more.read_bytes())
        if not other["verified"] or other["profile"]!="guidance" or other["layouts"]!=data["layouts"] or len(other["flights"])!=12:
            raise RuntimeError("Wrong virtual-goal recording")
        groups.append((other,{(r["layout"],r["method"]):r for r in other["flights"]}))
    cycle=0
    while gui.poll() is None:
        if server.poll() is not None or bridge.poll() is not None:raise RuntimeError("Display stopped")
        data,runs=groups[(cycle//count_layouts)%len(groups)]
        layout=data["layouts"][cycle%count_layouts]
        cycle+=1
        names=("APF-VG","PPO") if data["profile"]=="guidance" else NAMES
        pair=[runs[layout["id"],n] for n in names]
        traces=[navigation_trace(r) for r in pair]
        text=layout["family"].replace("_"," ").upper()+"   "+str(layout["layout_seed"])
        if data["profile"]=="qingyun2" and layout["family"]=="u_stress":
            text="REGRESSION   "+str(layout["layout_seed"])
        emit("reset")
        time.sleep(.22)
        emit("label",1,0,6.5,.2,("PX4 REPLAY   /   "+{"registered":"MAIN","qingyun2":"QINGYUN-2   /   MID-360","transfer":"FILTER","guidance":"DETOUR"}[data["profile"]]+"   /   ")+text)
        for j,dx in enumerate(OFF):
            for x,y,r in layout["obstacles"]:emit("post",x+dx,y,r)
            emit("goal",layout["goal"][0]+dx,layout["goal"][1])
            emit("label",j+2,dx,-5.13,.2,names[j]+"   /   OBSTACLE AVOIDANCE")
        ii=[0,0]
        last=[None,None]
        finished=[False,False]
        count=0
        # Both clocks start at navigation. Hold each measured endpoint while
        # the other controller finishes, without replaying recovery or landing.
        while not all(finished):
            if gui.poll() is not None:return
            started=time.monotonic()
            now=count*.16
            for j,r in enumerate(pair):
                if finished[j]:continue
                tr=traces[j]
                while ii[j]+1<len(tr) and tr[ii[j]+1][0]<=now:ii[j]+=1
                x,y,z=tr[ii[j]][1:4]
                finished[j]=ii[j]==len(tr)-1
                draw=int(last[j] is None or math.dist(last[j],(x,y))>.12 or finished[j])
                if draw:last[j]=(x,y)
                emit("pose",j,x+OFF[j],y,max(z,0.),draw)
                if finished[j]:
                    status=r["outcome"].upper()+"  "+format(r["nav_s"],".1f")+" s"
                    emit("label",j+2,OFF[j],-5.13,.2,names[j]+"   /   "+status)
            if count==0:
                print("Replay",cycle,layout["id"],data["profile"],names[0]+" left, PPO right",flush=True)
            count+=1
            time.sleep(max(.005,.095-(time.monotonic()-started)))
        print("Completed",cycle,layout["id"],"frames",count,"outcomes",*[r["outcome"] for r in pair],flush=True)
        time.sleep(.65)

tasks=[]
if __name__=="__main__":
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(0))
    try:replay()
    finally:
        for task in reversed(tasks):
            if task.poll() is None:task.terminate()
