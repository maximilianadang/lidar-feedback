"""Read horizontal wind from a Thies anemometer."""

from __future__ import annotations

import argparse
import sys
from contextlib import contextmanager, redirect_stdout
from dataclasses import dataclass
from functools import reduce
from importlib.util import module_from_spec, spec_from_file_location
from operator import xor
from pathlib import Path
from threading import Event, Thread
from time import monotonic

from .scan import WindReading


DEFAULT_READER = Path(__file__).resolve().parents[2] / ".deps/data_stream/thies3d_reader.py"


def _load_reader(path: Path):
    if not path.is_file():
        raise ValueError(f"Thies reader script not found at {path}")
    spec = spec_from_file_location("thies3d_reader", path)
    if spec is None or spec.loader is None:
        raise ValueError(f"cannot load Thies reader script at {path}")
    reader = module_from_spec(spec)
    try:
        spec.loader.exec_module(reader)
    except ModuleNotFoundError as error:
        if error.name != "serial":
            raise
        raise ValueError("install pyserial in the Python environment used for the scan") from error
    return reader


def _hex_byte(text: str, name: str) -> int:
    if len(text) != 2 or any(character not in "0123456789abcdefABCDEF" for character in text):
        raise ValueError(f"invalid Thies {name}")
    return int(text, 16)


def _wind_fields(raw: str, reader) -> tuple[float, float | None, str]:
    if ";" in raw:
        fields = raw.split(";")
        if len(fields) not in (6, 7):
            raise ValueError("expected a Thies azimuth telegram with six or seven fields")
        status, checksum = fields[-2:]
        payload = raw[: -len(checksum)]
        if reduce(xor, payload.encode("ascii"), 0) != _hex_byte(checksum, "checksum"):
            raise ValueError("Thies telegram checksum mismatch")
        speed = float(fields[0])
        return speed, float(fields[1]) if speed != 0 else None, status

    data = reader.parse_telegram(raw) or {}
    speed = data.get("wind_speed_horizontal")
    direction = data.get("wind_dir_azimuth")
    status = data.get("status")
    if speed is None or not isinstance(status, str):
        raise ValueError("Thies telegram lacks a horizontal speed, azimuth, or status")
    return speed, direction, status


def _validate_serial(baud: int, north_deg: float) -> None:
    if not 0 <= north_deg <= 360:
        raise ValueError("wind north bearing must be between 0 and 360 degrees")
    if type(baud) is not int or baud <= 0:
        raise ValueError("wind baud rate must be a positive integer")


def _verified_wind(raw: str, reader) -> WindReading:
    speed, direction, status = _wind_fields(raw, reader)
    # The low bit and bit 5 report general and static malfunctions.
    if _hex_byte(status, "status") & 0x21:
        raise ValueError(f"Thies reports a measurement fault (status {status})")
    return WindReading(speed, direction)


def _decode(raw: str, reader, north_deg: float) -> WindReading:
    reading = _verified_wind(raw, reader)
    if reading.wind_from_deg is not None:
        return WindReading(reading.speed_m_s, (reading.wind_from_deg + north_deg) % 360)
    return reading


def read_thies_wind(path: Path, port: str, baud: int, north_deg: float) -> WindReading:
    """Listen for one autonomous telegram and rotate its azimuth into true north."""
    _validate_serial(baud, north_deg)
    reader = _load_reader(path)
    with redirect_stdout(sys.stderr), reader.open_port(port, baud) as serial_port:
        raw = reader.read_telegram(serial_port)
    if raw is None:
        raise ValueError(f"no Thies telegram received from {port}")
    return _decode(raw, reader, north_deg)


@dataclass(frozen=True, slots=True)
class WindSample:
    received_at: float
    reading: WindReading


def _telegrams(serial_port, stop: Event):
    """Frame a continuous stream without consuming bytes after ETX."""
    frame = None
    while not stop.is_set():
        for byte in serial_port.read(min(256, serial_port.in_waiting or 1)):
            if byte == 2:  # STX
                frame = bytearray()
            elif frame is not None:
                if byte == 3:  # ETX
                    yield bytes(frame)
                    frame = None
                elif len(frame) < 256:
                    frame.append(byte)
                else:
                    frame = None


@contextmanager
def stream_thies_wind(path: Path, port: str, baud: int, north_deg: float):
    """Yield a nonblocking latest-sample getter while a thread owns serial reads."""
    _validate_serial(baud, north_deg)
    reader = _load_reader(path)
    with redirect_stdout(sys.stderr):
        serial_port = reader.open_port(port, baud)
    with serial_port:
        stop = Event()
        serial_port.timeout = 0.1
        latest: WindSample | OSError | None = None

        def receive() -> None:
            nonlocal latest
            try:
                for raw in _telegrams(serial_port, stop):
                    received_at = monotonic()
                    try:
                        reading = _decode(raw.decode("ascii").rstrip("\r\n"), reader, north_deg)
                    except ValueError:
                        continue
                    latest = WindSample(received_at, reading)
            except OSError as error:
                latest = error

        def sample() -> WindSample | None:
            current = latest
            if isinstance(current, OSError):
                raise RuntimeError(f"Thies serial read failed on {port}: {current}") from current
            return current

        thread = Thread(target=receive, name="thies-wind", daemon=True)
        thread.start()
        try:
            yield sample
        finally:
            stop.set()
            thread.join(timeout=1)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Print horizontal wind speed and bearing from the Thies.")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Thies serial port (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=9600, help="Thies serial baud rate (default: 9600)")
    parser.add_argument("--watch", action="store_true", help="Print readings continuously until Ctrl+C")
    args = parser.parse_args(argv)
    try:
        _validate_serial(args.baud, 0)
        reader = _load_reader(DEFAULT_READER)
        with redirect_stdout(sys.stderr):
            serial_port = reader.open_port(args.port, args.baud)
        with serial_port:
            while True:
                raw = reader.read_telegram(serial_port)
                if raw is None:
                    raise ValueError(f"no Thies telegram received from {args.port}")
                reading = _verified_wind(raw, reader)
                if reading.wind_from_deg is None:
                    print("Wind 0.00 m/s (calm)", flush=True)
                else:
                    print(f"Wind {reading.speed_m_s:.2f} m/s from {reading.wind_from_deg:g}° "
                          "(sensor frame)", flush=True)
                if not args.watch:
                    return 0
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as error:
        parser.exit(2, f"{parser.prog}: {error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
