"""Build a private, content-keyed plugin set inside the project QEMU guest."""

import fcntl
import hashlib
import os
from pathlib import Path
import subprocess as sp


def compile_one(directory, name, sources, packages, extra=()):
    """Do not reuse shared objects across toolchains or source changes."""
    if (not directory.is_relative_to(Path("/home/uav/uav-nav-runtime")) or
            b"linux,dummy-virt" not in Path("/sys/firmware/devicetree/base/compatible").read_bytes()):
        raise RuntimeError("The managed simulation guest is required")
    flags = sp.check_output(["pkg-config", "--cflags", "--libs", *packages], text=True).split()
    version = sp.check_output(["pkg-config", "--modversion", *packages])
    digest = hashlib.sha256(version + sp.check_output(["g++", "--version"]))
    opts = ["g++", "-std=c++17", "-fPIC", "-shared", "-O2", *sources, *flags]
    digest.update(repr(opts).encode())
    for src in (*sources, *extra):
        digest.update((directory / src).read_bytes())
    cache = Path.home() / "uav-nav-runtime" / "qingyun-cache"
    cache.mkdir(mode=0o700, exist_ok=True)
    target = cache / (name + "-" + digest.hexdigest())
    with (cache / "build.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not target.exists():
            print("Building", name, flush=True)
            tmp = target.with_suffix(".building")
            sp.run([*opts, "-o", str(tmp)], cwd=directory, check=True)
            os.replace(tmp, target)
        import shutil
        shutil.copyfile(target, directory / name)


def build(directory):
    compile_one(directory, "libWiaMid360.so", ["mid360.cc"], ["gz-sim8", "gz-plugin2", "gz-transport13", "gz-msgs10"])
    compile_one(directory, "observe.so", ["observe.cc"], ["gz-transport13", "gz-msgs10"], ["mid360_receiver.hh"])
    compile_one(directory, "libWiaPace.so", ["pace.cc"], ["gz-sim8", "gz-plugin2"])


if __name__ == "__main__":
    build(Path(__file__).resolve().parent)
