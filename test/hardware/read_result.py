#!/usr/bin/env python
"""Reset the board on a serial port and read the hardware-test report.

Prints the doctest report (the lines from the first "[doctest]" on) and exits
0 when the app prints "ESPP_HARDWARE_TESTS: PASS", 1 on FAIL, on a crash or a
reboot, or when no result arrives within the timeout. The whole serial output
is written to --log.

    python test/hardware/read_result.py --port /dev/ttyACM0 [--timeout 300]
        [--reset rts|watchdog|none]
    python test/hardware/read_result.py --replay <serial log>

A crash ("Guru Meditation", "abort() was called", "Backtrace:", a brownout)
fails at once, after reading on for a moment to capture the backtrace. So
does the board booting again after the app started (a second ROM "rst:" line
after an app_main / doctest line): a run that reboots part-way and then passes
on its next boot is not a pass.
The app is built with CONFIG_ESP_SYSTEM_PANIC_PRINT_HALT, so a panic halts
instead of rebooting.

--reset picks how the board is restarted: "rts" (default) pulses EN through
the RTS line, like esptool's hard reset; "watchdog" has esptool reset the chip
with its RTC watchdog, for a board that a reset through its USB-Serial/JTAG
lines leaves in the ROM download mode (seen on an ESP32-S3 after its app
rebooted into the bootloader); "none" only reads.

--replay reads a saved serial log instead of a port (to check this script).
"""

import argparse
import re
import subprocess
import sys
import time

RESULT = "ESPP_HARDWARE_TESTS: "

# A panic, an abort or a brownout: the run is over, whatever it printed so far.
CRASH_MARKERS = (
    "Guru Meditation",
    "abort() was called",
    "Backtrace:",
    "Brownout detector was triggered",
)

# The ROM's reset-reason line, the first line of every boot, e.g.
# "rst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)" or, on the ESP32,
# "rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)".
BOOT_LINE = re.compile(r"^rst:0x[0-9a-fA-F]+ \(")

# Lines that show the app (not just the bootloader) is running.
APP_STARTED_MARKERS = ("main_task: Calling app_main()", "[doctest]")

# How long to keep reading after a crash, for the backtrace (seconds).
CRASH_GRACE = 2.0


class Report:
    """Follows the serial output line by line and decides the result."""

    def __init__(self):
        self.in_report = False
        self.booted = False  # a boot line was seen
        self.app_started = False  # the app started since the last boot line
        self.result = None  # "PASS", "FAIL", ...
        self.failure = None  # why the run failed without a result line

    def done(self) -> bool:
        return self.result is not None or self.failure is not None

    def feed(self, line: str) -> None:
        """Takes one line (without its newline), printing what belongs in the report."""
        crashed = self.failure is not None
        if line.startswith("[doctest]"):
            self.in_report = True
        if self.in_report or crashed:
            print(line, flush=True)
        if crashed:
            return  # only collecting the backtrace now

        if BOOT_LINE.match(line):
            # A boot after one this script saw the app start in. Output from
            # before the first boot line (a previous run's, when the board
            # was not reset by this script) does not count.
            if self.booted and self.app_started:
                self.failure = "the board rebooted while the tests ran"
                print(line, flush=True)
                return
            self.booted = True
            self.app_started = False
            return
        if any(marker in line for marker in APP_STARTED_MARKERS):
            self.app_started = True
        if any(marker in line for marker in CRASH_MARKERS):
            self.failure = "the board crashed"
            if not self.in_report:
                print(line, flush=True)
            return
        if RESULT in line:
            self.result = line.split(RESULT, 1)[1].strip()
            if not self.in_report:
                print(line, flush=True)


def finish(report: Report, timeout, log: str) -> int:
    where = f"; the serial log is in {log}" if log else ""
    if report.failure is not None:
        print(f"FAIL: {report.failure}{where}", file=sys.stderr)
        return 1
    if report.result == "PASS":
        return 0
    if report.result is None:
        within = f"within {timeout:.0f} s" if timeout is not None else "in the log"
        print(f"no result {within}{where}", file=sys.stderr)
    return 1


def replay(path: str) -> int:
    report = Report()
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            report.feed(raw.rstrip("\r\n"))
            if report.result is not None:
                break
    return finish(report, None, path)


def open_port(port: str, deadline: float):
    import serial  # pyserial, part of the ESP-IDF python environment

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


def hard_reset(ser) -> None:
    # the reset esptool does: EN low through RTS, with IO0 (DTR) released
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    # drop what the previous run printed, so its output (e.g. its app_main
    # line) is not taken for this boot's
    ser.reset_input_buffer()
    ser.rts = False


def watchdog_reset(port: str) -> None:
    subprocess.run([sys.executable, "-m", "esptool", "--port", port, "--after", "watchdog-reset",
                    "chip-id"], check=True, stdout=subprocess.DEVNULL)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port")
    source.add_argument("--replay", metavar="LOG", help="read a saved serial log instead")
    parser.add_argument("--timeout", type=float, default=300)
    parser.add_argument("--log", default=None)
    parser.add_argument("--reset", choices=("rts", "watchdog", "none"), default="rts",
                        help="how to restart the board before reading (default rts)")
    args = parser.parse_args()

    if args.replay:
        return replay(args.replay)

    import serial

    deadline = time.monotonic() + args.timeout
    if args.reset == "watchdog":
        watchdog_reset(args.port)
    ser = open_port(args.port, time.monotonic() + 15)
    if args.reset == "rts":
        hard_reset(ser)

    log = open(args.log, "w", encoding="utf-8") if args.log else None
    report = Report()
    pending = b""
    try:
        while time.monotonic() < deadline and not report.done():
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
                report.feed(line)
                if report.result is not None:
                    break
        if report.failure is not None:
            # read on for a moment: the backtrace follows the crash line
            grace_end = time.monotonic() + CRASH_GRACE
            while time.monotonic() < grace_end:
                try:
                    chunk = ser.read(4096)
                except serial.SerialException:
                    break
                pending += chunk
                *lines, pending = pending.split(b"\n")
                for raw in lines:
                    line = raw.decode("utf-8", errors="replace").rstrip("\r")
                    if log:
                        log.write(line + "\n")
                    report.feed(line)
    finally:
        if log:
            log.close()
        ser.close()

    return finish(report, args.timeout, args.log)


if __name__ == "__main__":
    sys.exit(main())
