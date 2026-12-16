import json,sys,tarfile
from pathlib import Path
p=Path(sys.argv[1])
approved=json.loads((p/"jobs.json").read_bytes())
with tarfile.open(p/"return.tar.gz","r:gz") as tf:
    for f in tf:
        if f.name.split('/')[0] not in approved or not(f.isfile() or f.isdir()) or f.size>100*1024**2:
            raise RuntimeError("Unexpected guest entry")
        if f.isfile() and (p/f.name).exists():raise RuntimeError("Record exists")
        tf.extract(f,p,filter="data")
