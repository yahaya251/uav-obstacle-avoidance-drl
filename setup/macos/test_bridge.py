"""Check Finder routing and passive transfer without starting Lima."""
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
import runpy
import tarfile
import unittest

HERE = Path(__file__).resolve().parent
BRIDGE = runpy.run_path(str(HERE / "bridge.py"))
MONITOR = BRIDGE["MONITOR"]
CHECK = "validation/check-20260102T030405.000000001Z.txt"


def capture(extra=None):
    stream = BytesIO()
    with tarfile.open(fileobj=stream, mode="w:gz") as archive:
        for name in sorted(MONITOR | {CHECK}):
            member = tarfile.TarInfo(name)
            member.size = 2
            archive.addfile(member, BytesIO(b"{}"))
        if extra:
            archive.addfile(extra)
    stream.seek(0)
    return stream


class BridgeTests(unittest.TestCase):
    def test_launchers(self):
        runner = HERE / "start.command"
        self.assertTrue(runner.is_file())
        launchers = list((HERE / "Launchers").glob("*.command"))
        self.assertEqual(len(launchers), 13)
        for script in launchers + [runner]:
            raw = script.read_bytes()
            self.assertTrue(raw.startswith(b"#!/bin/bash\n"))
            self.assertNotIn(b"\r", raw)
            if script != runner:
                self.assertIn(b"/../start.command", raw)

    def test_runtime_package(self):
        out = BytesIO()
        BRIDGE["pack"](out)
        out.seek(0)
        with tarfile.open(fileobj=out) as archive:
            items = archive.getmembers()
            self.assertEqual(len(items), 17)
            self.assertTrue(all(x.isfile() and not x.uname and not x.gname for x in items))
            self.assertIn("project/simulation/run.sh", archive.getnames())
            self.assertIn("ubuntu-start.sh", archive.getnames())
            self.assertNotIn("project/setup/lima.yaml", archive.getnames())

    def test_capture_boundaries(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp) / "live-20260102T030405.000000001Z"
            link = tarfile.TarInfo(CHECK.replace("check", "scan"))
            link.type, link.linkname = tarfile.SYMTYPE, "../outside"
            invalid = [tarfile.TarInfo(n) for n in ("../escape", "/global", "unknown", CHECK)]
            for member in [link, *invalid]:
                with self.subTest(name=member.name), self.assertRaises((ValueError, FileExistsError)):
                    BRIDGE["receive"](capture(member), out)
                self.assertFalse(out.exists())
            BRIDGE["receive"](capture(), out)
            self.assertEqual((out / CHECK).read_bytes(), b"{}")
            with self.assertRaises(ValueError):
                BRIDGE["receive"](capture(), out)


if __name__ == "__main__":
    unittest.main()
