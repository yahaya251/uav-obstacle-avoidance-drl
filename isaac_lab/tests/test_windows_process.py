"""A background process inheriting the Kit log must not stall the batch."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class WorkerTest(unittest.TestCase):
    def test_inherited_output_does_not_delay_exit(self):
        wrapper = Path(__file__).resolve().parents[1] / "windows_process.py"
        with tempfile.TemporaryDirectory() as folder:
            worker = Path(folder) / "example worker.py"
            flag = Path(folder) / "release"
            worker.write_text(
                "import subprocess, sys\n"
                "code = 'import os, sys, time\\nfor i in range(300):\\n"
                " if not os.path.isdir(os.path.dirname(sys.argv[1])) or os.path.exists(sys.argv[1]): break\\n time.sleep(.1)'\n"
                "subprocess.Popen([sys.executable, '-c', code, sys.argv[1]], "
                "stdout=sys.stdout, stderr=sys.stderr)\n"
                "print('worker stdout')\n"
                "print('worker stderr', file=sys.stderr)\n"
                "sys.exit(23)\n", encoding="utf-8")
            try:
                result = subprocess.run([sys.executable, str(wrapper), str(worker), str(flag)],
                                        capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 23, result.stderr)
                self.assertEqual(result.stdout.splitlines(), ["worker stdout", "worker stderr"])
            finally:
                flag.touch()


if __name__ == "__main__":
    unittest.main()
