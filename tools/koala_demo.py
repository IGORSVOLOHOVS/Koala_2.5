#!/usr/bin/env python3
"""Run examples/koala_test against the virtual robot of tools/koala_sim.py.

    python3 tools/koala_demo.py                # scripted session, checks the output
    python3 tools/koala_demo.py --interactive  # you type the menu commands yourself

The scripted session types "ms 100 100" (motor speed), "u" (ultrasonic
sensors), a key to leave the sensor view, "s" (stop) and "q" (quit) into the
koala_test menu, prints everything koala_test shows and exits non-zero when an
expected answer of the virtual controller is missing. No robot, serial port or
key is needed. Linux only (pty, termios).
"""

import os
import pty
import re
import select
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import koala_sim  # noqa: E402

KOALA_TEST = os.path.join(ROOT, "examples", "koala_test")
LIB_DIR = os.path.join(ROOT, "build-x86", "lib")

# (text to type, text koala_test must print afterwards)
SCRIPT = [
    ("ms 100 100\n", "speeds to set: 100 100 with speed"),
    ("u\n", "Push any key to end program"),
    ("x", "option: "),          # any key leaves the sensor view
    ("s\n", "option: "),
    ("q\n", None),
]

EXPECTED = [
    "Koala version: A  revision: 10",
    "PID set to default values",
    "speeds to set: 100 100 with speed",
    "US sensors : distance [cm]",
    "Front left",
    "Object in range 25..250cm",
]


def start_simulator():
    master, slave, path = koala_sim.open_pty()
    stop = threading.Event()
    thread = threading.Thread(target=koala_sim.serve, args=(master,),
                              kwargs={"stop": stop.is_set}, daemon=True)
    thread.start()

    def close():
        stop.set()
        thread.join(1)
        os.close(master)
        os.close(slave)
    return path, close


def child_env(port):
    env = dict(os.environ)
    env["KOALA_PORT"] = port
    env["LD_LIBRARY_PATH"] = LIB_DIR + os.pathsep + env.get("LD_LIBRARY_PATH", "")
    env.setdefault("TERM", "xterm")
    return env


def read_until(fd, text, timeout, out):
    """Read the child's output into out until text appears after the last mark."""
    start = len(out[0])
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if text is not None and text in out[0][start:]:
            return True
        ready, _, _ = select.select([fd], [], [], 0.1)
        if ready:
            try:
                data = os.read(fd, 4096)
            except OSError:
                return text is None
            if not data:
                return text is None
            chunk = data.decode("utf-8", "replace")
            out[0] += chunk
            sys.stdout.write(chunk)
            sys.stdout.flush()
    return text is None


def scripted(port):
    pid, fd = pty.fork()
    if pid == 0:
        os.execve(KOALA_TEST, [KOALA_TEST], child_env(port))
    out = [""]
    ok = read_until(fd, "option: ", 10, out)
    for keys, answer in SCRIPT:
        if not ok:
            break
        time.sleep(0.3)
        os.write(fd, keys.encode())
        if answer is None:
            read_until(fd, None, 3, out)
        else:
            ok = read_until(fd, answer, 10, out)
            if keys == "u\n":
                time.sleep(0.6)          # let the sensor view refresh a few times
    try:
        os.kill(pid, 15)
    except ProcessLookupError:
        pass
    os.waitpid(pid, 0)
    os.close(fd)

    plain = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", out[0])
    missing = [e for e in EXPECTED if e not in plain]
    errors = [l for l in plain.splitlines() if "ERROR" in l]
    print("\n\n--- koala demo check ---")
    if missing or errors or not ok:
        for e in missing:
            print("missing: %s" % e)
        for e in errors:
            print("error line: %s" % e.strip())
        print("FAIL")
        return 1
    print("OK: koala_test talked to the virtual Koala on %s (synthetic data)" % port)
    return 0


def main():
    if not os.path.exists(KOALA_TEST):
        sys.exit("koala_test is not built: run 'make' first")
    port, close = start_simulator()
    print("virtual Koala 2.5 on %s" % port, flush=True)
    try:
        if "--interactive" in sys.argv[1:]:
            return subprocess.call([KOALA_TEST], env=child_env(port))
        return scripted(port)
    finally:
        close()


if __name__ == "__main__":
    sys.exit(main())
