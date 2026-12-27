"""Make an offline orbit viewer from measured positions. No vehicle commands."""
from pathlib import Path
import json,sys
P=Path(__file__).resolve().parents[1]
def encode(o):return json.dumps(o,separators=(",",":"),allow_nan=False).replace("<","\\u003c")
def render(o):
    return (P/"Display/Orbit.html.in").read_text("utf8").replace("@DATA@",encode(o)).encode("utf8")
def live(dest,bank,vehicle=None):
    assert len(bank)==6 and all(k==v["id"] for k,v in bank.items())
    html=render(dict(live=True,layouts=bank,vehicle=vehicle))
    if vehicle:html=html.replace(b"X500 flight review",b"Qingyun-2 flight review")
    (dest/"Live-3D.html").write_bytes(html)
def clip(r):
    tr=r["trace"]
    begin=next(t[0] for t in tr if t[3]>.08)-1.
    stopped=r["disarm_s"] is None
    if stopped:
        assert r["outcome"]=="collision" and not r["integration_pass"]
    end=tr[-1][0] if stopped else r["disarm_s"]+1.5
    points=[t[:4]+t[-2:] for t in tr if begin<=t[0]<=end]
    assert points[0][0]<0<r["nav_s"]
    # Timestamps are rounded to four decimals. The terminal sample can be the last one.
    assert r["nav_s"]<points[-1][0] or (stopped and abs(points[-1][0]-r["nav_s"])<=.0001)
    assert len(points)>100 and all(len(t)==6 and 0<t[-2]<30 for t in points)
    assert all(t[0]<=u[0] for t,u in zip(points,points[1:]))
    return dict(trace=points,**{n:r[n] for n in ("layout","method","nav_s","outcome","disarm_s","contact_nav_s","decision_count","contacts","integration_pass")})
def single(folder,record,layout):
    """One verified navigation trace. No entries are added to the study matrix."""
    assert record['layout']==layout['id'] and record['method'] in ('APF','PPO','PPO-v1','APF-VG')
    tags={'registered':'Main interface','transfer':'Approach filter','guidance':'Virtual goal'}
    group=dict(name=tags[record['profile']],link='checked-flight.json',flights=[clip(record)])
    result=render(dict(live=False,single=True,layouts={layout['id']:layout},groups={'main':group}))
    for dest,raw in ((folder/"checked-flight.json",encode(record).encode('ascii')),(folder/"Flight-3D.html",result)):
        if not dest.exists():
            with dest.open('xb') as f:f.write(raw)
        if dest.read_bytes()!=raw:raise ValueError('Changed single flight output '+dest.name)
    print('Verified replay',record['layout'],record['method'],record['outcome'],'navigation',record['nav_s'],
          'recovery',record['integration_pass'],'battery pass. Max gap',round(record['max_gap_s'],3),
          'decisions',record['decision_count'],'references',record['px4_moving_refs'],flush=True)
def make(base,verify=False):
    groups={}
    order=None
    count=0
    for k,folder,title,link,n in [("main","","Main test","Compare.html",14),("filter","Transfer","Approach filter","Transfer/Compare.html",14),("detour","Guidance","Virtual goal","Guidance/Compare.html",6)]:
        source=base/folder/"study.json"
        if folder and not source.exists():continue
        data=json.loads(source.read_bytes())
        assert data["verified"] and len(data["flights"])==n
        if order is None:order=data["layouts"]
        else:assert order==data["layouts"]
        assert len(set((r["method"],r["layout"]) for r in data["flights"]))==n
        groups[k]=dict(name=title,link=link,flights=[clip(r) for r in data["flights"]])
        count+=n
    output=render(dict(live=False,layouts={l["id"]:l for l in order},groups=groups))
    dest=base/"Flight-3D.html"
    if not verify:dest.write_bytes(output)
    if dest.read_bytes()!=output:raise ValueError("Orbit view does not match the recordings")
    print("3D record checked.",count,"flights,",len(order),"layouts.")
if __name__=="__main__":
    d=Path(sys.argv[1]).resolve()
    if not d.is_relative_to(P/"Runs"):raise ValueError("Use a local simulator output directory")
    if "--single" in sys.argv:
        sys.path.insert(0,str(P/"Tools"))
        import audit
        case=(d/sys.argv[3]).resolve()
        if not (d.parent==P/"Runs" and d.name.startswith("live-") and case.is_relative_to(d)
                and case.parent.name=="single" and (case/"status.json").is_file()):raise ValueError("Expected one independent measurement")
        record=audit.inspect(case,d)
        single(d,record,audit.BANK[record["layout"]])
    elif "--live" in sys.argv:
        assert (d/"feed.js").is_file()
        live(d,json.loads((P.parent/"CrossSim/Policy/layouts.json").read_bytes()))
    else:make(d,"--check" in sys.argv)
