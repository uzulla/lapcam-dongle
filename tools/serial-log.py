#!/usr/bin/env python3
"""Print the dongle's serial console for a while, optionally after sending one command line.

    python3 tools/serial-log.py <port> <seconds> [command]

Uses only the standard library (runs on the build host as is) and opens the port without
resetting the chip.
"""
import os
import select
import sys
import termios
import time

fd = os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
attrs = termios.tcgetattr(fd)
attrs[0] = attrs[1] = attrs[3] = 0  # raw: no echo, no line editing
termios.tcsetattr(fd, termios.TCSANOW, attrs)
if len(sys.argv) > 3:
    os.write(fd, (sys.argv[3] + "\n").encode())
end = time.time() + float(sys.argv[2])
while time.time() < end:
    if select.select([fd], [], [], 0.3)[0]:
        try:
            sys.stdout.write(os.read(fd, 4096).decode(errors="replace"))
            sys.stdout.flush()
        except OSError:
            break
