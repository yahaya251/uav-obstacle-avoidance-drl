"""Read-only view of a fresh guest batch. This process has no ROS connection."""
import os,sys,json,math,threading,subprocess
from pathlib import Path
import gi
gi.require_version("Gtk","3.0")
from gi.repository import GLib,Gtk
import cairo

bank=json.loads(Path("layouts.json").read_bytes())
state={"case":None,"samples":[],"finished":False}
window=Gtk.Window(title="WIA3002   |   Live simulator telemetry")
window.set_default_size(990,735)
screen=Gtk.DrawingArea()
window.add(screen)
def apply(packet):
    if "case" in packet:state.update(packet);state["samples"]=[]
    elif "samples" in packet:state["samples"].extend(packet["samples"])
    else:state.update(packet)
    screen.queue_draw()
    return False

def worker():
    with subprocess.Popen([sys.executable,"-B","-u",str(Path(sys.argv[1]).resolve())],stdout=subprocess.PIPE,text=True) as proc:
        for row in proc.stdout:GLib.idle_add(apply,json.loads(row))
        if proc.wait():GLib.idle_add(apply,{"error":"The viewer connection stopped."})

def draw(widget,g):
    w=widget.get_allocated_width()
    h=widget.get_allocated_height()
    g.scale(w/990,h/735)
    def color(s):g.set_source_rgb(*(int(s[i:i+2],16)/255 for i in (0,2,4)))
    def title(x,y,label,s=18,c="dceef4"):
        color(c);g.select_font_face("DejaVu Sans");g.set_font_size(s);g.move_to(x,y);g.show_text(str(label))
    def dot(x,y,r,c):
        color(c);g.arc(335+48*x,395-48*y,48*r,0,math.tau);g.fill()
    color("0b192b");g.paint()
    title(46,41,"GAZEBO   /   PX4 SITL   /   ROS 2",17,"65e3df")
    name=state["case"]
    if not name:title(46,100,"Waiting for the flight stack",28);return
    key,method=name.split("+")
    l=bank[key]
    title(46,80,key.replace("_"," ")+"     "+method,27)
    title(700,46,"Flight %d of %d"%(state["index"],state["n"]),22)
    color("233c52");g.set_line_width(1)
    for i in range(13):
        g.move_to(47+48*i,107);g.line_to(47+48*i,683)
        g.move_to(47,107+48*i);g.line_to(623,107+48*i)
    g.stroke()
    for x,y,r in l["obstacles"]:dot(x,y,r,"f7ad58")
    dot(*l["start"],.16,"899bb5");dot(*l["goal"],.35,"6de89b")
    rec=state["samples"]
    if rec:
        p=rec[-1]
        col="fb89cb" if method=="APF" else "fec773" if method=="APF-VG" else "48e3e5"
        color(col);g.set_line_width(3)
        for r in rec:g.line_to(335+r[2]*48,395-r[3]*48)
        g.stroke()
        dot(p[2],p[3],.21,col)
        for i in [-1,1]:
            for j in [-1,1]:dot(p[2]+i*.21,p[3]+j*.21,.106,col)
        status="LAST SAMPLE" if state["finished"] else "LIVE"
        title(679,134,status+"  /  "+p[1].upper(),21,col)
        for i,(k,v) in enumerate([("Sim time","%.2f s"%p[0]),("Height","%.2f m"%p[4]),("Decisions",p[7]),
                    ("Speed","%.2f m/s"%p[14]),("Battery","%.2f V"%p[5]),("Message age","%.2f s"%p[13]),("Armed","yes" if p[9] else "no")]):
            title(679,196+57*i,k,17,"acc1cf");title(828,196+57*i,v,19)
        title(679,616,"Orange    obstacle",16,"f7ad58")
        title(679,645,"Green      goal",16,"6de89b")
    else:title(660,140,"Preflight checks",21)
    title(46,714,state.get("error","Observer only. See the flight directory for the verified outcome."),15,"aac0d4")
screen.connect("draw",draw)
window.connect("destroy",Gtk.main_quit)
window.show_all()
threading.Thread(target=worker,daemon=True).start()
Gtk.main()
