#!/usr/bin/env python3
"""Virtual Koala 2.5 microcontroller on a pseudo-terminal (Linux only).

The simulator opens a pty, prints the path of its slave side and answers the
ASCII serial protocol used by libkoala (src/koala_robot.c): one upper-case
command letter, comma separated integer arguments, '\\r'; the reply starts with
the lower-case letter. All sensor values are synthetic and deterministic, so no
robot is needed.

    python3 tools/koala_sim.py                 # prints e.g. /dev/pts/3
    KOALA_PORT=/dev/pts/3 ./examples/koala_test

Only the Python standard library is used.
"""

import math
import os
import select
import sys
import time
import tty

US_NUMBER = 9          # KOALA_US_SENSORS_NUMBER
US_NO_OBJECT = 1000    # KOALA_US_NO_OBJECT_IN_RANGE
# synthetic room: distance [cm] seen by each US sensor when the robot is idle
US_BASE = [120, 80, 55, 40, 55, 80, 120, US_NO_OBJECT, US_NO_OBJECT]

FIRMWARE_VERSION = "A"
FIRMWARE_REVISION = 10


class KoalaSim:
    """State of the virtual robot and the reply for each protocol command."""

    def __init__(self):
        self.speed = [0, 0]         # pulses / 10 ms
        self.position = [0, 0]      # pulses
        self.target = None          # position target (F command)
        self.auto_mask = 0          # A command
        self.us_mask = 511          # C command
        self.io_dir = 0
        self.io_out = [0, 0, 0, 0]
        self.ticks = 0              # advances once per handled command

    # -- synthetic sensors -------------------------------------------------
    def step(self):
        self.ticks += 1
        for i in range(2):
            self.position[i] += self.speed[i]

    def us_values(self):
        # objects get closer while the robot drives forward
        advance = (self.position[0] + self.position[1]) // 400
        values = []
        for i, base in enumerate(US_BASE):
            if not self.us_mask & (1 << i):
                values.append(2000)                     # disabled sensor
            elif base == US_NO_OBJECT:
                values.append(US_NO_OBJECT)
            else:
                values.append(max(25, base - advance + (self.ticks + i) % 3))
        return values

    def accel(self):
        # 10 samples of x,y,z; z ~ 1 g (KOALA_ACCEL_G = 1/16384 g)
        return [v for k in range(10)
                for v in (int(200 * math.sin((self.ticks + k) / 5)), 0, 16384)]

    def gyro(self):
        turn = self.speed[1] - self.speed[0]
        return [v for _ in range(10) for v in (0, 0, turn * 10)]

    # -- protocol ----------------------------------------------------------
    def handle(self, line):
        """Return the reply (without line ending) to one command line."""
        self.step()
        cmd, args = line[:1], line[2:]
        try:
            nums = [int(x) for x in args.split(",") if x != ""]
        except ValueError:
            nums = []

        def pair(a, b):
            return "%d,%d" % (a, b)

        if cmd == "A":
            self.auto_mask = nums[0] if nums else 0
            return "a"
        if cmd == "B":
            # read as 7 raw bytes: "b,A,10" + line end
            return "b,%s,%02d" % (FIRMWARE_VERSION, FIRMWARE_REVISION)
        if cmd == "C":
            if len(nums) >= 2:
                self.us_mask, self.io_dir = nums[0], nums[1]
            return "c"
        if cmd in "DKL" and len(nums) >= 2:
            self.speed = nums[:2]
            self.target = None
            return cmd.lower()
        if cmd == "E":
            return "e," + pair(*self.speed)
        if cmd == "F" and len(nums) >= 2:
            self.target = nums[:2]
            self.position = nums[:2]   # reached immediately
            self.speed = [0, 0]
            return "f"
        if cmd == "G":
            return "g," + ",".join(str(v) for v in self.us_values())
        if cmd in "HJWXS":
            if cmd == "S" and len(nums) >= 5:
                self.io_out = nums[1:5]
            return cmd.lower()
        if cmd == "I" and len(nums) >= 2:
            self.position = nums[:2]
            return "i"
        if cmd == "M":
            return "m," + ",".join(str(v) for v in self.accel())
        if cmd == "N":
            return "n," + ",".join(str(v) for v in self.gyro())
        if cmd == "O":
            return "o," + pair(abs(self.speed[0]) // 20, abs(self.speed[1]) // 20)
        if cmd == "P":
            return "p," + pair(*self.position)
        if cmd == "Q":
            return "q,A,7,4600.0000,N,00600.0000,E,12:00:%02d,01.01.26,0.0,500" % (self.ticks % 60)
        if cmd == "R":
            count = nums[2] if len(nums) >= 3 else 1
            return "r," + ",".join(str((nums[1] + k) % 256 if len(nums) > 1 else 0)
                                   for k in range(count))
        if cmd == "T":
            io = sum(v << i for i, v in enumerate(self.io_out))
            return "t,%d,0" % io
        if cmd == "U":
            return "u,512,%d" % (256 + self.ticks % 16)
        if cmd == "V":
            return "v,0,%d,-120,0" % (160 - (self.ticks // 50) % 10)   # 0.1 V units
        if cmd == "Y":
            moving = 1 if self.speed != [0, 0] else 0
            reached = 1 if self.target is not None else 0
            return "y,%d,%d,%d,%d" % (moving, moving, reached, reached)
        if cmd == "Z":
            self.__init__()
            return "z"
        if cmd == "?":
            return "!,2,32,104"
        if cmd == "&":
            return "@,120,-40,%d" % (400 + (self.speed[1] - self.speed[0]))
        return "?"  # unknown command: the library reports an error

    def auto_lines(self):
        """Lines pushed spontaneously when auto monitoring mode is on."""
        out = []
        m = self.auto_mask
        if m & 1:
            out.append("g," + ",".join(str(v) for v in self.us_values()))
        if m & 2:
            out.append("e," + "%d,%d" % tuple(self.speed))
        if m & 4:
            out.append("p," + "%d,%d" % tuple(self.position))
        if m & 8:
            out.append("o,%d,%d" % (abs(self.speed[0]) // 20, abs(self.speed[1]) // 20))
        if m & 16:
            out.append("m," + ",".join(str(v) for v in self.accel()))
        if m & 32:
            out.append("n," + ",".join(str(v) for v in self.gyro()))
        if m & 64:
            out.append("q,A,7,4600.0000,N,00600.0000,E,12:00:00,01.01.26,0.0,500")
        if m & 128:
            out.append("$GPGGA,120000.00,4600.0000,N,00600.0000,E,1,07,1.0,500.0,M,,,,")
        if m & 256:
            out.append("@,120,-40,400")
        return out


def open_pty():
    """Create the pty pair; return (master fd, slave fd, slave path)."""
    master, slave = os.openpty()
    tty.setraw(slave)
    return master, slave, os.ttyname(slave)


def serve(master, sim=None, stop=None, log=None):
    """Answer commands on master until stop() is true (or forever)."""
    sim = sim or KoalaSim()
    pending = b""
    next_auto = time.monotonic()
    while stop is None or not stop():
        ready, _, _ = select.select([master], [], [], 0.05)
        if ready:
            try:
                data = os.read(master, 1024)
            except OSError:
                break
            pending += data
            while b"\r" in pending or b"\n" in pending:
                cut = min(i for i in (pending.find(b"\r"), pending.find(b"\n")) if i >= 0)
                line, pending = pending[:cut].decode("ascii", "replace"), pending[cut + 1:]
                if not line:
                    continue
                reply = sim.handle(line)
                if log:
                    log("%s -> %s" % (line, reply))
                os.write(master, (reply + "\n").encode("ascii"))
        if sim.auto_mask and time.monotonic() >= next_auto:
            next_auto = time.monotonic() + 0.1
            for line in sim.auto_lines():
                os.write(master, (line + "\n").encode("ascii"))


def main():
    verbose = "-v" in sys.argv[1:]
    master, _slave, path = open_pty()
    print(path, flush=True)
    sys.stderr.write("koala_sim: virtual Koala 2.5 on %s (export KOALA_PORT=%s), Ctrl-C to stop\n"
                     % (path, path))
    log = (lambda s: sys.stderr.write("koala_sim: %s\n" % s)) if verbose else None
    try:
        serve(master, log=log)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
