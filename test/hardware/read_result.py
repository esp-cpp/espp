#!/usr/bin/env python
"""Reset the board on a serial port and read the hardware-test report.

Prints the doctest report (the lines from the first "[doctest]" on) and exits
0 when the app prints "ESPP_HARDWARE_TESTS: PASS", 1 on FAIL or when no result
arrives within the timeout. The whole serial output is written to --log.

    python test/hardware/read_result.py --port /dev/ttyACM0 [--timeout 300]
"""

import argparse
import sys
import time

import serial  # pyserial, part of the ESP-IDF python environment

RESULT = "ESPP_HARDWARE_TESTS: "


def open_port(port: str, deadline: float) -> serial.Serial:
    # a USB serial port can disappear for a moment while the board resets
    while True:
        try:
            return serial.Serial(port, 115200, timeout=0.2)
        except serial.SerialException:
            if time.monotonic() > deadline:
                raise
            time.sleep(0.2)


def hard_reset(ser: serial.Serial) -> None:
    # the reset esptool does: EN low through RTS, with IO0 (DTR) released
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", required=True)
    parser.add_argument("--timeout", type=float, default=300)
    parser.add_argument("--log", default=None)
    parser.add_argument("--no-reset", action="store_true",
                        help="read without resetting the board first")
    args = parser.parse_args()

    deadline = time.monotonic() + args.timeout
    ser = open_port(args.port, time.monotonic() + 15)
    if not args.no_reset:
        hard_reset(ser)

    log = open(args.log, "w", encoding="utf-8") if args.log else None
    in_report = False
    result = None
    pending = b""
    try:
        while time.monotonic() < deadline and result is None:
            try:
                chunk = ser.read(4096)
            except serial.SerialException:
                # re-enumerated by the reset: open it again
                ser.close()
                ser = open_port(args.port, time.monotonic() + 15)
                continue
            if not chunk:
                continue
            pending += chunk
            *lines, pending = pending.split(b"\n")
            for raw in lines:
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                if log:
                    log.write(line + "\n")
                if line.startswith("[doctest]"):
                    in_report = True
                if in_report:
                    print(line, flush=True)
                if RESULT in line:
                    result = line.split(RESULT, 1)[1].strip()
                    if not in_report:
                        print(line, flush=True)
                    break
    finally:
        if log:
            log.close()
        ser.close()

    if result == "PASS":
        return 0
    if result is None:
        print(f"no result within {args.timeout:.0f} s"
              + (f"; the serial log is in {args.log}" if args.log else ""),
              file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
