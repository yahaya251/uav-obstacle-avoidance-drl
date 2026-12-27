"""Local evidence index. Source traces are immutable. Only personal review notes can change."""
from pathlib import Path
import sqlite3, json, gzip, sys, hashlib, os, argparse
ROOT=Path(__file__).resolve().parents[1]
SCHEMA="""
PRAGMA foreign_keys=ON;
CREATE TABLE IF NOT EXISTS measurement (
 id TEXT PRIMARY KEY, series TEXT NOT NULL, split TEXT NOT NULL, layout TEXT NOT NULL, method TEXT NOT NULL,
 outcome TEXT CHECK(outcome IN ('success','collision','timeout')), nav REAL NOT NULL,
 exit REAL, after REAL, path REAL, clearance REAL, recovery TEXT, source TEXT NOT NULL, sha256 TEXT NOT NULL);
CREATE INDEX IF NOT EXISTS split_idx ON measurement(series,split,layout,method);
CREATE TABLE IF NOT EXISTS note (
 id TEXT PRIMARY KEY REFERENCES measurement(id), body TEXT NOT NULL CHECK(length(body) between 1 and 1000),
 modified TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP, revision INTEGER NOT NULL DEFAULT 1);
CREATE TRIGGER IF NOT EXISTS protect_row BEFORE UPDATE ON measurement BEGIN SELECT RAISE(ABORT,'Immutable measurement'); END;
CREATE TRIGGER IF NOT EXISTS protect_original BEFORE DELETE ON measurement BEGIN SELECT RAISE(ABORT,'Immutable measurement'); END;
"""
def platform_page(base):
    """Find a shipped or newly audited Qingyun review. Legacy runs have study.json."""
    return base/"Review.html" if base.name=="Fixtures" else base/"review/Review.html"


def transfer_page(base):
    return base/"Transfer.html" if base.name=="Fixtures" else base/"transfer/Transfer.html"


def platform_values(base):
    sys.path.insert(0,str(ROOT.parent/"Platform"))
    from render import load as checked_review
    page=platform_page(base)
    data=checked_review(page, base)
    groups=[("Gazebo run 1",data["gazebo"]["cases"]),("Isaac Lab",data["isaac"]["cases"])]
    if "replication" in data:
        groups.append(("Gazebo run 2",data["replication"]["gazebo"]["cases"]))
    supplement=transfer_page(base)
    if supplement.is_file():
        from render import extract
        from regression import validate
        extra=extract(supplement)
        validate(extra,data)
        # The extra Isaac records are already present in the original layout bank.
        groups.append(("Gazebo regression",extra["gazebo"]))
    for name,items in groups:
        regression=name=="Gazebo regression"
        source=supplement if regression else page
        for row in items:
            series=name
            elapsed=row["nav_s"] if "nav_s" in row else row["steps"]/10
            metric="N/A"
            if "log_sha256" in row:
                metric="Pass" if row["integration_pass"] else "Failed"
            original=row.get("log_sha256") or data["isaac"]["raw_sha256"]["episodes.json.gz"]
            yield ("|".join((series,row["layout"],row["method"])),series,row.get("split","regression" if regression else "paired"),
                   row["layout"],row["method"],row["outcome"],elapsed,row.get("exit_s"),
                   row.get("post_exit_s") if row["outcome"]=="success" else None,
                   row["path_m"],row["min_clearance_m"],metric,source.relative_to(base).as_posix(),original)


def values(base):
    if platform_page(base).is_file():
        yield from platform_values(base)
        return
    for series,sub in (("Gazebo main","study.json"),("Gazebo filter","Transfer/study.json"),("Gazebo detour","Guidance/study.json")):
        if sub.startswith(("Transfer","Guidance")) and not (base/sub).exists():continue
        raw=(base/sub).read_bytes()
        sha=hashlib.sha256(raw).hexdigest()
        data=json.loads(raw)
        if not data["verified"] or len(data["flights"])!=(6 if series=="Gazebo detour" else 14):raise ValueError("Incomplete flight matrix")
        for r in data["flights"]:
            outcome=r["outcome"]
            t=r["nav_s"]
            yield ("|".join([series,r["layout"],r["method"]]),series,"paired",r["layout"],r["method"],outcome,t,r["exit_s"],
                r["post_exit_s"] if outcome=="success" else None,r["path_m"],r["min_clearance_m"],
                "Pass" if r["integration_pass"] else "Failed",sub if data.get("replay") else r["case_path"]+"/capture",sha)
    for series,sub in (("Isaac main","isaac/episodes.json.gz"),("Isaac sensitivity","sensitivity/episodes.json.gz"),("Isaac factorial","Ablation/episodes.json.gz"),("Isaac holdout","Replication/episodes.json.gz")):
        if series=="Isaac holdout" and not (base/"Replication/summary.json").exists():continue
        if series=="Isaac factorial" and not (base/"Ablation/summary.json").exists():continue
        if sub.startswith("sensitivity") and not (base/sub).exists():continue
        raw=(base/sub).read_bytes()
        sha=hashlib.sha256(raw).hexdigest()
        for r in json.loads(gzip.decompress(raw)):
            end=r["steps"]/10
            exit_t=r["exit_step"]/10 if r["exit_step"] is not None else None
            outcome="success" if r["success"] else "timeout" if r["timeout"] else "collision"
            yield ("|".join([series,r["layout_id"],r["controller"]]),series,r["split"],r["layout_id"],r["controller"],
                outcome,end,exit_t,end-exit_t if outcome=="success" and exit_t is not None else None,r["path_length_m"],
                r["min_clearance_m"],"N/A",sub,sha)
def load(base,memory=False):
    if memory:target=":memory:"
    else:
        dest=ROOT/"Review"
        dest.mkdir(exist_ok=True)
        name=base.name
        if platform_page(base).is_file():
            digest=hashlib.sha256(platform_page(base).read_bytes())
            if transfer_page(base).is_file():digest.update(transfer_page(base).read_bytes())
            name="qingyun-"+name+"-"+digest.hexdigest()[:16]
        target=dest/(name+".sqlite3")
    db=sqlite3.connect(target,timeout=5)
    db.executescript(SCHEMA)
    src=sorted(values(base))
    with db:
        db.executemany("INSERT INTO measurement VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?) ON CONFLICT(id) DO NOTHING",src)
        if db.execute("SELECT * FROM measurement ORDER BY id").fetchall()!=src:
            raise ValueError("Database and source disagree. Preserve private notes and rebuild an index from the verified study.")
    return db

def search(db,scope="All",method="All",outcome="All",layout="",split="All"):
    return db.execute("""SELECT m.*,coalesce(n.body,''),coalesce(n.revision,0) FROM measurement m LEFT JOIN note n USING(id)
      WHERE (?='All' OR m.series=?) AND (?='All' OR m.method=?) AND (?='All' OR m.outcome=?)
      AND instr(lower(m.layout),lower(?))>0 AND (?='All' OR m.split=?)
      ORDER BY m.layout,m.series,m.method""",(scope,scope,method,method,outcome,outcome,layout,split,split)).fetchall()
def store(db,key,body,revision):
    with db:
        if not revision:
            cur=db.execute("INSERT INTO note(id,body) VALUES (?,?) ON CONFLICT(id) DO NOTHING",(key,body.strip()))
        elif body is None:cur=db.execute("DELETE FROM note WHERE id=? AND revision=?",(key,revision))
        else:cur=db.execute("UPDATE note SET body=?,modified=CURRENT_TIMESTAMP,revision=revision+1 WHERE id=? AND revision=?",(body.strip(),key,revision))
        if cur.rowcount!=1:raise ValueError("The note changed. Refresh and try again.")
def verify(base):
    db=load(base,True)
    src=sorted(values(base))
    if platform_page(base).is_file():
        assert len(search(db,scope="Gazebo run 1"))==18
        assert len(search(db,scope="Isaac Lab"))==318
        assert len(search(db,scope="Isaac Lab",split="standard"))==180
        assert len(search(db,scope="Isaac Lab",split="varied"))==120
        assert len(search(db,scope="Gazebo run 2")) in (0,18)
        n=9 if transfer_page(base).is_file() else 0
        assert len(search(db,scope="Gazebo regression",split="regression"))==n
        assert len(src)==len(search(db))==336+len(search(db,scope="Gazebo run 2"))+n
        if n:
            for key in ("91000","91005","91020"):
                assert len(search(db,layout=key))==6
        return check_notes(db,src,"Gazebo run 1")
    rows=search(db,scope="Gazebo main")
    if (base/"Guidance/study.json").exists():assert len(search(db,scope="Gazebo detour",method="APF-VG"))==6
    if (base/"Ablation/summary.json").exists():assert len(search(db,scope="Isaac factorial"))==1908
    if (base/"Replication/summary.json").exists():
        assert len(search(db,scope="Isaac holdout"))==720
        finding=search(db,"Isaac holdout","APF-VG",layout="93060")
        assert len(finding)==1 and finding[0][3]=="u_stress-93060"
    assert len(rows)==14 and len(search(db,scope="Isaac main",split="standard"))==180
    check_notes(db,src,"Gazebo main")


def check_notes(db,src,series):
    assert len(search(db,layout="' OR 1=1 --"))==0
    u=search(db,series,"PPO",layout="50009")
    assert len(u)==1 and u[0][3]=="u_trap-50009"
    key=u[0][0]
    store(db,key,"Compare exit time",0)
    assert next(r for r in search(db) if r[0]==key)[14:] == ("Compare exit time",1)
    store(db,key,"Checked against the recorder",1)
    try:store(db,key,"Conflicting edit",1)
    except ValueError:pass
    else:raise AssertionError("Concurrent edit not blocked")
    assert next(r for r in search(db) if r[0]==key)[14:]==("Checked against the recorder",2)
    store(db,key,None,2)
    assert not db.execute("SELECT * FROM note").fetchall()
    for stmt in ("DELETE FROM measurement WHERE id=?","UPDATE measurement SET outcome='timeout' WHERE id=?"):
        try:db.execute(stmt,(key,))
        except sqlite3.IntegrityError:db.rollback()
        else:raise AssertionError("Mutable flight rows")
    assert db.execute("SELECT * FROM measurement ORDER BY id").fetchall()==src
    assert db.execute("PRAGMA integrity_check").fetchone()==("ok",)
    print("SQLite review verified",len(src),"measurements. Note CRUD, query, integrity, concurrent edit and protected source tests passed.")
    db.close()

def view(base):
    import tkinter as tk
    from tkinter import ttk,messagebox
    import webbrowser
    db=load(base)
    platform=platform_page(base).is_file()
    label="Qingyun-2" if platform and base.name=="Fixtures" else base.name
    series=[r[0]for r in db.execute("SELECT DISTINCT series FROM measurement ORDER BY 1")]
    if not platform:
        series.sort(key=lambda t:t!="Gazebo main")
    app=tk.Tk()
    app.title("WIA3002    |    Flight records and review")
    app.configure(background="#f4f7fa")
    app.geometry("1260x800")
    app.minsize(960,620)
    style=ttk.Style()
    style.theme_use("clam")
    style.configure(".",font=("Segoe UI",10),background="#f4f7fa",foreground="#16344b")
    style.configure("Treeview",rowheight=29,background="white",fieldbackground="white",borderwidth=0)
    style.configure("Treeview.Heading",font=("Segoe UI Semibold",10),background="#dbe9ee")
    style.map("Treeview",background=[("selected","#0b696f")],foreground=[("selected","white")])
    style.configure("TButton",padding=(10,5),background="#e3eef1")
    tk.Label(app,text="Flight records    /    "+label,anchor="w",background="#122e44",foreground="white",
             font=("Segoe UI Semibold",19),padx=20,pady=14).pack(fill="x")
    area=ttk.Frame(app,padding=(20,12))
    area.pack(fill="both",expand=True)
    controls=ttk.Frame(area)
    controls.pack(fill="x")
    fields=[]
    for j,(label,options,width) in enumerate([("Experiment",series,21),
        ("Method",[r[0] for r in db.execute("SELECT DISTINCT method FROM measurement ORDER BY 1")],16),
        ("Result",["success","timeout","collision"],12),("Layout or seed",[],20),("Sample",["paired","standard","varied"],12)]):
        ttk.Label(controls,text=label).grid(row=0,column=j,sticky="w")
        w=ttk.Combobox(controls,state="readonly",values=["All"]+options,width=width) if options else ttk.Entry(controls,width=width)
        w.grid(row=1,column=j,padx=(0,10),pady=5,sticky="w")
        if options:w.current(int(j==0))
        fields.append(w)
    count=ttk.Label(controls,text="")
    count.grid(row=1,column=6,padx=13)
    frame=ttk.Frame(area)
    frame.pack(fill="both",expand=True,pady=8)
    cols=("Experiment","Sample","Layout","Method","Outcome","Nav s","Exit s","After s","Path m","Margin m","Link" if platform else "Landing","Note")
    tree=ttk.Treeview(frame,columns=cols,show="headings",height=13,selectmode="browse")
    for k,w in zip(cols,(134,76,170,101,80,60,60,60,62,76,67,48)):
        tree.column(k,width=w,minwidth=38,anchor="w" if w>=76 else "center")
        tree.heading(k,text=k,anchor="w" if w>=76 else "center")
    ybar=ttk.Scrollbar(frame,orient="vertical",command=tree.yview)
    ybar.pack(side="right",fill="y")
    tree.configure(yscrollcommand=ybar.set)
    tree.pack(fill="both",expand=True)
    tree.tag_configure("collision",foreground="#9b3219")
    tree.tag_configure("timeout",foreground="#76550b")
    detail=ttk.Label(area,font=("Segoe UI Semibold",10))
    detail.pack(fill="x")
    ttk.Label(area,text=("Simulation seconds. Margin uses the 0.3394 m disk. Link shows the flight integration check. Replay selection opens the matching simulation and controller." if platform else "Times use simulation seconds. After exit requires both an exit and arrival. Margin uses the 0.20 m disk proxy.")).pack(anchor="w",pady=3)
    ttk.Label(area,text="Private review note    /    Saved locally, separate from the experiment",font=("Segoe UI Semibold",10)).pack(anchor="w",pady=(7,4))
    note=tk.Text(area,height=3,wrap="word",font=("Segoe UI",11),background="white",relief="solid",highlightthickness=0,borderwidth=1)
    note.pack(fill="x")
    bar=ttk.Frame(area)
    bar.pack(fill="x",pady=7)
    rows={}
    active=None
    def select(event=None):
        nonlocal active
        selection=tree.selection()
        active=rows.get(selection[0]) if selection else None
        detail.configure(text=active[12]+"    /    source SHA-256 "+active[13][:14] if active else "No selection")
        note.delete("1.0","end")
        if active:note.insert("1.0",active[14])
    def refresh(key=None):
        records=search(db,*(w.get() for w in fields))
        tree.delete(*tree.get_children())
        rows.clear()
        for r in records:
            rows[r[0]]=r
            vals=list(r[1:6])+["—" if t is None else f"{t:.3f}" for t in r[6:11]]+[r[11],"Yes" if r[14] else ""]
            tree.insert("","end",iid=r[0],values=vals,tags=(r[5],))
        count.configure(text=f"{len(rows)} rows")
        if rows:
            target=key if key in rows else next(iter(rows))
            tree.selection_set(target)
            tree.see(target)
        select()
    def save(remove=False):
        if not active:return
        body=note.get("1.0","end").strip()
        if remove:
            if not active[15] or not messagebox.askyesno("Delete note","Delete this local review note? Flight records are protected."):return
            body=None
        elif not 0<len(body)<=1000:
            messagebox.showinfo("Length","A review note may contain 1 to 1000 characters.")
            return
        try:store(db,active[0],body,active[15])
        except ValueError as e:messagebox.showwarning("Note",str(e))
        refresh(active[0])
    def folder():
        if active:
            src=(base/active[12]).resolve()
            if src.is_relative_to(base) and src.exists():
                directory=src if src.is_dir() else src.parent
                if sys.platform=="win32":os.startfile(directory)
                else:webbrowser.open(directory.as_uri())
    def replay():
        if not active:return
        if platform:
            from urllib.parse import urlencode
            kind={"Gazebo run 1":"gazebo","Gazebo run 2":"repeat","Isaac Lab":"isaac","Gazebo regression":"regression"}[active[1]]
            fragment=urlencode({"track":kind,"layout":active[3],"method":active[4]})
            page=transfer_page(base) if kind=="regression" else platform_page(base)
            webbrowser.open(page.as_uri()+"#"+fragment)
            return
        ids=[x["id"] for x in json.loads((base/"study.json").read_bytes())["layouts"]]
        if active[1]=="Isaac holdout":
            left=active[4] if active[4]!="PPO" else "APF-VG"
            webbrowser.open((base/"Replication/Compare.html").as_uri()+"#id="+active[3]+"&left="+left+"&right=PPO")
            return
        if active[1]=="Isaac factorial":
            webbrowser.open((base/"Ablation/Compare.html").as_uri()+"#id="+active[3]+"&left="+active[4]+"&right=short2-PPO-27")
            return
        if active[1].startswith("Isaac"):
            left=active[4] if active[4]!="PPO" else "APF"
            webbrowser.open((base/"Isaac-All.html").as_uri()+"#id="+active[3]+"&left="+left+"&right=PPO")
            return
        if active[3] not in ids:
            raise ValueError("Unknown Gazebo layout")
        page=base/{"Gazebo filter":"Transfer","Gazebo detour":"Guidance"}.get(active[1],"")/"Compare.html"
        webbrowser.open(page.as_uri()+"#scene-"+str(ids.index(active[3])+1))
    tree.bind("<<TreeviewSelect>>",select)
    tree.bind("<Double-1>",lambda _:replay())
    fields[3].bind("<Return>",lambda _:refresh())
    ttk.Button(controls,text="Query",command=refresh).grid(row=1,column=5)
    for title,fun in (("Save note",save),("Delete note",lambda:save(True)),("Open records",folder),("Replay selection",replay)):
        ttk.Button(bar,text=title,command=fun).pack(side="left",padx=(0,8))
    refresh()
    app.mainloop()
    db.close()
if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("study",type=Path)
    parser.add_argument("--check",action="store_true")
    args=parser.parse_args()
    base=args.study.resolve()
    if base.parent!=ROOT/"Runs" and base!=ROOT.parent/"Platform/Fixtures":
        raise SystemExit("Expected project study folder or the published platform profile")
    if args.check:verify(base)
    else:view(base)
