"""Forward Kit output until the requested Python process exits.

A Kit background service can inherit stdout and live for as long as a
different GUI. Reading that pipe to EOF would block the next experiment.
Give the worker a private temporary file and follow only that worker's PID.
"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def follow(arguments):
    flags = os.O_RDONLY | getattr(os, "O_BINARY", 0) | getattr(os, "O_TEMPORARY", 0)
    with tempfile.NamedTemporaryFile(prefix="isaac-", buffering=0) as output:
        with os.fdopen(os.open(output.name, flags), "rb", buffering=0) as reader:
            command = [sys.executable, "-B", "-u", *arguments]
            with subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=output,
                                  stderr=subprocess.STDOUT, close_fds=True) as child:
                while True:
                    code = child.poll()
                    while chunk := reader.read(65536):
                        sys.stdout.buffer.write(chunk)
                        sys.stdout.buffer.flush()
                    if code is not None:
                        return code
                    try:
                        child.wait(timeout=0.2)
                    except subprocess.TimeoutExpired:
                        pass


if __name__ == "__main__":
    if len(sys.argv) < 2 or not Path(sys.argv[1]).is_file():
        raise SystemExit("Expected an Isaac Lab entry script.")
    raise SystemExit(follow(sys.argv[1:]))
