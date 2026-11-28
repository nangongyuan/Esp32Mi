#!/usr/bin/env python
"""Talk to the board over its USB-Serial/JTAG console.

    python tools/mi_console.py --boot             reset, print the boot banner
    python tools/mi_console.py status heap        open, send commands, print the answers
    python tools/mi_console.py --watch 30 status   read for 30 s after the commands

The port is opened with DTR/RTS parked high, which is what the ESP32-S3 USB-Serial/JTAG driver
uses to decide "do not reset", so a status query does not reboot a board that is running fine.
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: python -m pip install pyserial")


def open_port(port, baud):
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 0.2
    s.dtr = False   # parked high on the USB-JTAG bridge => no reset
    s.rts = False
    s.open()
    return s


def read_for(s, seconds):
    end = time.time() + seconds
    out = []
    while time.time() < end:
        chunk = s.read(4096)
        if chunk:
            out.append(chunk.decode("utf-8", "replace"))
    return "".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("commands", nargs="*", help="CLI commands to send, one line each")
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--boot", action="store_true", help="pulse reset first (DTR/RTS dance)")
    ap.add_argument("--watch", type=float, default=2.0, help="seconds to read after the last command")
    args = ap.parse_args()

    s = open_port(args.port, args.baud)
    if args.boot:
        s.dtr = True
        s.rts = True
        time.sleep(0.15)
        s.rts = False   # EN low->high; the ROM samples GPIO0 (BOOT) which is pulled up
        time.sleep(0.15)
        s.dtr = False
        time.sleep(0.3)
    sys.stdout.write(read_for(s, 1.0 if args.boot else 0.4))

    for cmd in args.commands:
        s.write((cmd + "\r\n").encode())
        time.sleep(0.25)
        sys.stdout.write(read_for(s, 0.6))

    sys.stdout.write(read_for(s, args.watch))
    s.close()


if __name__ == "__main__":
    main()
