#!/usr/bin/env python3
"""Hold COM3 open for a long binding session -- because close() resets the chip.

Why this exists: on ESP32-S3 (USB-Serial-JTAG / hwcdc), dropping DTR when the
port is closed triggers a hardware reset. Every time a helper script opened the
port, opened a 10-minute bind window and exited, the exit itself reset the board
and silently killed the window. The symptom is "the device advertises for two
seconds then the phone can never find it again".

This process opens the port with DTR/RTS already low (so opening does NOT
reset), issues one `mijia bind <sec>` and then stays alive, streaming everything
to a log file. Commands can be injected without touching the port:

    echo 'mijia log' > .tmp/mj_cmd

The loop picks it up, runs it, and deletes the file.

Usage:
    python tools/mj_serial_hold.py [COM3] [1800] ["<startup cli command>"]

The optional third argument replaces the default `mijia bind <window>` startup
command, so the same hold-a-port trick works for the presence pairing window:

    python tools/mj_serial_hold.py COM3 600 "pair 600"
"""

import os
import sys
import time

import serial

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(ROOT, ".tmp")
LOG = os.path.join(TMP, "mj_serial.log")
CMD = os.path.join(TMP, "mj_cmd")

port = sys.argv[1] if len(sys.argv) > 1 else "COM3"
window = int(sys.argv[2]) if len(sys.argv) > 2 else 1800
startup = sys.argv[3] if len(sys.argv) > 3 else ("mijia bind %d" % window)

os.makedirs(TMP, exist_ok=True)
for p in (CMD,):
    if os.path.exists(p):
        os.remove(p)

s = serial.Serial()
s.port = port
s.baudrate = 115200
s.timeout = 0.2
s.dtr = False          # must be set BEFORE open, otherwise the open resets the chip
s.rts = False
s.open()
time.sleep(0.3)
s.reset_input_buffer()

log = open(LOG, "w", encoding="utf-8", buffering=1)
log.write("=== hold %s window=%ds pid=%d ===\n" % (port, window, os.getpid()))

s.write(("\n%s\n" % startup).encode())
log.write("[cmd] %s\n" % startup)

deadline = time.time() + window + 600
last_mtime = 0.0

while time.time() < deadline:
    data = s.read(4096)
    if data:
        log.write(data.decode("utf-8", "replace"))
    if os.path.exists(CMD):
        mt = os.path.getmtime(CMD)
        if mt != last_mtime:
            last_mtime = mt
            try:
                cmd = open(CMD, encoding="utf-8").read().strip()
                os.remove(CMD)
            except OSError:
                cmd = ""
            if cmd:
                log.write("\n[cmd] %s\n" % cmd)
                s.write((cmd + "\n").encode())
    time.sleep(0.05)

log.write("\n=== hold exit (window elapsed) ===\n")
log.close()
s.close()   # this one WILL reset the board; window is over anyway
