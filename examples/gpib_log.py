"""Linux UART receiver. Append JSON lines with independent host/MCU clocks.
Use record_visa() in the host process that actually calls VISA.
"""
import argparse
import datetime
import errno
import json
import os
import sys
import time

VISA = {0: "VI_SUCCESS", 0xBFFF0015: "VI_ERROR_TMO",
        0xBFFF0030: "VI_ERROR_ABORT", 0xBFFF005F: "VI_ERROR_NLISTENERS",
        0xBFFF0060: "VI_ERROR_NCIC", 0xBFFF000E: "VI_ERROR_INV_OBJECT",
        0xBFFF003E: "VI_ERROR_IO", 0xBFFF0067: "VI_ERROR_NSUP_OPER",
        0xBFFF0072: "VI_ERROR_RSRC_BUSY", 0xBFFF0078: "VI_ERROR_INV_PARAMETER"}


def visa_fields(value):
    raw = int(value) & 0xFFFFFFFF
    return dict(visa_status=f"0x{raw:08X}", visa_name=VISA.get(raw, "UNKNOWN"),
                visa_signed=raw - 2**32 if raw >= 2**31 else raw)


def append(fd, source, fields):
    now = datetime.datetime.now(datetime.timezone.utc).isoformat()
    row = dict(source=source, utc=now, host_ns=time.monotonic_ns(), data=fields)
    data = (json.dumps(row, separators=(",", ":")) + "\n").encode()
    if os.write(fd, data) != len(data):
        raise OSError("short log write")


def open_log(path):
    return os.open(path, os.O_CREAT | os.O_WRONLY | os.O_APPEND, 0o600)


def record_visa(path, operation, status, tag=None):
    """Call from the VISA application with a real signed/unsigned ViStatus."""
    fd = open_log(path)
    try:
        append(fd, "visa_host", dict(operation=operation, tag=tag, **visa_fields(status)))
    finally:
        os.close(fd)


def parse(line):
    tokens = line.decode("ascii").split()
    if not tokens or tokens[0] != "G1":
        raise ValueError("not a G1 record")
    fields = {}
    for word in tokens[1:]:
        key, value = word.split("=", 1)
        if not key or not value or key in fields:
            raise ValueError("invalid field")
        number = value.isdecimal() or (key == "code" and value.startswith("-") and value[1:].isdecimal())
        fields[key] = int(value) if number else value
    counters = ("epoch", "us")
    if fields["ev"] in ("HEARTBEAT", "SNAPSHOT"):
        # Out-of-band frames never advance the trace ring cursor.
        if "seq" in fields or "lost" in fields:
            raise ValueError("unexpected ring fields")
    else:
        counters += ("seq", "lost")
    for key in counters:
        if not isinstance(fields.get(key), int) or not 0 <= fields[key] < 2**64:
            raise ValueError(key)
    if fields["ev"] == "VISA":
        fields.update(visa_fields(int(str(fields["visa_status"]), 0)))
    if fields["ev"] in ("API_FAIL", "API_REJECT") and "visa_hint" in fields:
        fields["visa_hint_name"] = VISA.get(int(str(fields["visa_hint"]), 0), "UNKNOWN")
    return fields


def receive(src, fd, echo=False, *, serial=False):
    buf = bytearray()
    discard = False
    previous = None
    while True:
        try:
            chunk = os.read(src, 4096)
        except OSError as exc:
            if not serial or exc.errno not in (errno.EIO, errno.ENODEV, errno.ENXIO):
                raise
            chunk = b""  # A disconnected TTY can report EOF or an I/O error.
        if not chunk:
            if buf or discard:
                append(fd, "receiver", {"ev": "TRUNCATED"})
            if serial:
                append(fd, "receiver", {"ev": "DISCONNECTED"})
                raise SystemExit("GPIB serial port disconnected")
            return
        for byte in chunk:
            if byte != 10:
                if len(buf) < 384:
                    buf.append(byte)
                else:
                    discard = True
                continue
            try:
                if discard:
                    raise ValueError("long line")
                fields = parse(buf)
                if "seq" in fields:
                    epoch, seq = fields["epoch"], fields["seq"]
                    if previous and epoch == previous[0]:
                        delta = seq - previous[1] - 1
                        # A normal wrap agrees with the MCU's unsigned loss count.
                        if delta % (2**64) != fields["lost"]:
                            if delta < 0:
                                fields["seq_restart"] = True
                            else:
                                fields["observed_gap"] = delta
                    previous = epoch, seq
                append(fd, "uart", fields)
                if echo:
                    print(buf.decode("ascii").rstrip(), flush=True)
            except (KeyError, ValueError):
                append(fd, "receiver", {"ev": "BAD_LINE"})
            buf.clear()
            discard = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", help="Linux serial port or - for stdin")
    parser.add_argument("log", help="append-only JSONL")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--echo", action="store_true")
    args = parser.parse_args()
    fd = open_log(args.log)
    try:
        if args.device == "-":
            receive(sys.stdin.fileno(), fd, args.echo)
            return
        import termios
        import tty
        speed = getattr(termios, f"B{args.baud}", None)
        if speed is None or args.baud <= 0:
            parser.error("unsupported baud rate")
        port = os.open(args.device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            old = termios.tcgetattr(port)
            try:
                tty.setraw(port, termios.TCSANOW)
                cfg = termios.tcgetattr(port)
                cfg[2] &= ~(termios.CSTOPB | getattr(termios, "CRTSCTS", 0))
                cfg[2] |= termios.CLOCAL | termios.CREAD
                cfg[4] = cfg[5] = speed
                termios.tcsetattr(port, termios.TCSANOW, cfg)
                os.set_blocking(port, True)
                append(fd, "receiver", {"ev": "OPEN", "baud": args.baud})
                receive(port, fd, args.echo, serial=True)
            finally:
                try:
                    termios.tcsetattr(port, termios.TCSANOW, old)
                except termios.error as exc:
                    # A hung-up port may no longer support restoring its mode.
                    if exc.args[0] not in (errno.EIO, errno.ENODEV, errno.ENXIO):
                        raise
        finally:
            os.close(port)
    finally:
        os.close(fd)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
