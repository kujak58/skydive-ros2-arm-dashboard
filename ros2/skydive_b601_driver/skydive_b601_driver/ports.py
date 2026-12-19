"""Serial ports the arm could be on, and the port used last time.

The last port is kept in a small text file (``port_file``; in Docker a volume)
so that the driver connects by itself on the next start, without ``port:=``.
"""

from __future__ import annotations

import json
import os
from glob import glob
from pathlib import Path


def serial_ports(dev: str = "/dev") -> list[str]:
    """/dev/serial/by-id/* (stable across replugging) first, then the
    /dev/ttyACM* and /dev/ttyUSB* that have no by-id name."""
    by_id = sorted(glob(f"{dev}/serial/by-id/*"))
    named = {os.path.realpath(p) for p in by_id}
    plain = sorted(
        p
        for p in glob(f"{dev}/ttyACM*") + glob(f"{dev}/ttyUSB*")
        if os.path.realpath(p) not in named
    )
    return by_id + plain


def load_port(path: str | Path | None) -> str:
    """The saved port, "" without a file (or an unreadable one)."""
    if not path:
        return ""
    try:
        return Path(path).read_text(encoding="utf-8").strip()
    except OSError:
        return ""


def save_port(path: str | Path | None, port: str) -> None:
    """Raises OSError when the file cannot be written."""
    if not path:
        return
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(port + "\n", encoding="utf-8")
    tmp.replace(path)


def load_offsets(path: str | Path | None) -> dict[str, float]:
    """Joint offsets (rad of the motor, set with SET ZERO HERE) kept in a JSON
    file; {} without a file. Raises ValueError for a file that is not a
    {joint: number} map."""
    if not path:
        return {}
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError:
        return {}
    data = json.loads(text)
    if not isinstance(data, dict) or not all(
        isinstance(k, str) and isinstance(v, (int, float)) and not isinstance(v, bool)
        for k, v in data.items()
    ):
        raise ValueError(f"{path}: not a {{joint: rad}} map")
    return {k: float(v) for k, v in data.items()}


def save_offsets(path: str | Path | None, offsets: dict[str, float]) -> None:
    """Raises OSError when the file cannot be written."""
    if not path:
        return
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(offsets, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    tmp.replace(path)
