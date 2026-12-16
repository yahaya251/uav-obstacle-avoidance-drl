"""Exchange the passive simulator and its measured outputs with the Lima guest."""
from io import BytesIO
from pathlib import Path
import re
import shutil
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DESKTOP = "setup/ubuntu-desktop"
FILES = (
    "setup/bootstrap-ubuntu.sh", "setup/versions.env",
    "src/uav_nav/__init__.py", "src/uav_nav/core.py",
    "simulation/run.sh", "simulation/build_assets.py", "simulation/launch.py",
    "simulation/check.py", "simulation/dashboard.html", "simulation/monitor.py",
    "simulation/verify_capture.py", "simulation/verify_graph.py", "simulation/verify_scan.py",
)
MONITOR = {"monitor/" + name for name in (
    "monitor.jsonl", "monitor.csv", "run_summary.json", "status.json"
)}
VALIDATION = re.compile(r"validation/(check|scan)-[0-9]{8}T[0-9]{6}\.[0-9]{9}Z\.txt")
RUN = re.compile(r"live-[0-9]{8}T[0-9]{6}\.[0-9]{9}Z")


def pack(stream):
    sources = {"project/" + path: ROOT / path for path in FILES}
    for name in ("start.sh", "control.py", "desktop-action.sh", "install-desktop.sh"):
        sources["ubuntu-start.sh" if name == "start.sh" else name] = ROOT / DESKTOP / name
    with tarfile.open(fileobj=stream, mode="w|gz") as archive:
        for name, source in sources.items():
            if source.resolve() != source or not source.is_file():
                raise ValueError(f"Expected a regular project file at {source}")
            data = source.read_bytes()
            member = tarfile.TarInfo(name)
            member.mode = 0o755 if name.endswith(".sh") else 0o644
            member.size = len(data)
            archive.addfile(member, BytesIO(data))


def receive(stream, target):
    if not RUN.fullmatch(target.name) or target.exists() or target.is_symlink():
        raise ValueError("Choose a completed run with no existing local copy.")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as folder:
        stage = Path(folder) / target.name
        for name in ("monitor", "validation"):
            (stage / name).mkdir(parents=True)
        remaining = 256 * 1024 * 1024
        with tarfile.open(fileobj=stream, mode="r|gz") as archive:
            for member in archive:
                remaining -= member.size
                if (not member.isfile() or member.issparse() or member.size < 0 or remaining < 0
                        or member.name not in MONITOR and not VALIDATION.fullmatch(member.name)):
                    raise ValueError("Unexpected file in capture stream.")
                with archive.extractfile(member) as source, (stage / member.name).open("xb") as out:
                    shutil.copyfileobj(source, out)
        if not all((stage / name).is_file() for name in MONITOR):
            raise ValueError("Incomplete capture stream.")
        stage.rename(target)


if __name__ == "__main__":
    if sys.argv[1:] == ["pack"]:
        pack(sys.stdout.buffer)
    elif len(sys.argv) == 3 and sys.argv[1] == "receive":
        receive(sys.stdin.buffer, Path(sys.argv[2]))
    else:
        raise SystemExit("Usage: bridge.py pack | receive NEW_RUN_DIRECTORY")
