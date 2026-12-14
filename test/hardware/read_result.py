#!/usr/bin/env python
"""Reset the board on a serial port and read the hardware-test report.

Prints the doctest report (the lines from the first "[doctest]" on) and exits
0 when the app prints "ESPP_HARDWARE_TESTS: PASS", 1 on FAIL or when no result
arrives within the timeout. The whole serial output is written to --log.

    python test/hardware/read_result.py --port /dev/ttyACM0 [--timeout 300]
        [--reset rts|watchdog|none]

--reset picks how the board is restarted: "rts" (default) pulses EN through
the RTS line, like esptool's hard reset; "watchdog" has esptool reset the chip
with its RTC watchdog, for a board that a reset through its USB-Serial/JTAG
lines leaves in the ROM download mode (seen on an ESP32-S3 after its app
rebooted into the bootloader); "none" only reads.
"""

import argparse
import subprocess
import sys
import time

import serial  # pyserial, part of the ESP-IDF python environment

RESULT = "ESPP_HARDWARE_TESTS: "


def open_port(port: str, deadline: float) -> serial.Serial:
    # a USB serial port can disappear for a moment while the board resets
    while True:
        try:
            # release DTR / RTS before opening: opening with them asserted can
            # reset the board (or hold it in download mode) on USB-Serial/JTAG
            ser = serial.Serial(None, 115200, timeout=0.2)
            ser.port = port
            ser.dtr = False
            ser.rts = False
            ser.open()
            return ser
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


def watchdog_reset(port: str) -> None:
    subprocess.run([sys.executable, "-m", "esptool", "--port", port, "--after", "watchdog-reset",
                    "chip-id"], check=True, stdout=subprocess.DEVNULL)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", required=True)
    parser.add_argument("--timeout", type=float, default=300)
    parser.add_argument("--log", default=None)
    parser.add_argument("--reset", choices=("rts", "watchdog", "none"), default="rts",
                        help="how to restart the board before reading (default rts)")
    args = parser.parse_args()

    deadline = time.monotonic() + args.timeout
    if args.reset == "watchdog":
        watchdog_reset(args.port)
    ser = open_port(args.port, time.monotonic() + 15)
    if args.reset == "rts":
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
