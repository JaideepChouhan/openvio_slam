"""Listen to an idle OpenVIO Uno without ROS. Opening serial can reset the board."""
import argparse
import struct
import time
from pathlib import Path

HEADER = struct.Struct("<QI")  # monotonic receipt ns, serial chunk length


def capture(port, directory, seconds):
    import serial

    directory.mkdir(parents=True, exist_ok=True)
    stop = directory / "stop"
    if stop.exists():
        raise FileExistsError(stop)
    with (directory / "chunks.bin").open("xb") as out, serial.Serial(
        port, 115200, timeout=0.1, exclusive=True
    ) as link:
        start = time.monotonic()
        flush = start
        while time.monotonic() - start < seconds:
            chunk = link.read(1)
            if chunk:
                chunk += link.read(link.in_waiting)
                out.write(HEADER.pack(time.monotonic_ns(), len(chunk)) + chunk)
            if time.monotonic() >= flush:
                out.flush()
                if stop.exists():
                    break
                flush = time.monotonic() + 0.5
        # Preserve the end of observation even if a failed sensor fell silent.
        out.write(HEADER.pack(time.monotonic_ns(), 0))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--seconds", type=int, default=600)
    args = parser.parse_args()
    capture(args.port, args.directory, args.seconds)
