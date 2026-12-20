"""One-second application traffic counters at the robot bridge, in server time."""
from collections import deque
from contextlib import closing
from functools import lru_cache
import sqlite3
import threading
import time

import msgpack

WINDOW = 300
WIRE = ("rx", "tx", "hello", "reply")


def blank():
    return dict(rx=0, tx=0, rx_bytes=0, tx_bytes=0, dbm=None)


def count(row, kind, frames):
    direction = "rx" if kind in ("hello", "rx") else "tx"
    row[direction] += 1
    row[direction + "_bytes"] += sum(map(len, frames))


def signal(row, diagnostics):
    value = diagnostics.get("wifi_dbm") if isinstance(diagnostics, dict) else None
    row["dbm"] = value if type(value) in (float, int) and -127 <= value < 0 else None


class Traffic:
    """Retain completed seconds, including silent ones, even with no open browser."""
    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._start = clock()
        self._second = 0
        self._bins = deque(maxlen=WINDOW)
        self._row = blank()
        self._lock = threading.Lock()

    def _advance(self):
        second = int(self._clock() - self._start)
        if second > self._second + WINDOW:
            self._second = second - WINDOW
            self._row = blank()
        while self._second < second:
            self._bins.append(self._row)
            self._row = blank()
            self._second += 1

    def observe(self, kind, frames):
        if kind in WIRE:
            with self._lock:
                self._advance()
                count(self._row, kind, frames)

    def note_wifi(self, diagnostics):
        with self._lock:
            signal(self._row, diagnostics)

    def history(self, seconds):
        with self._lock:
            self._advance()
            return dict(end=self._second, rows=list(self._bins)[-seconds:])


def replay_history(reader, seconds):
    """Use original frames, including for archives recorded before the graphs."""
    end = reader.ns // 1_000_000_000
    start = max(0, end - seconds)
    # Cache only finalized seconds and only the five scalar values. Never
    # retain a reader, a camera frame, or an active playback session.
    rows = []
    for block in range(start // 10, end // 10):
        first = block * 10
        rows.extend(_block(reader.uri, first, 10)[max(0, start-first):])
    first = max(start, end - end % 10)
    if first < end:
        rows.extend(_block(reader.uri, first, end-first))
    return dict(end=end, rows=rows)


@lru_cache(maxsize=256)
def _block(uri, start, length):
    rows = [blank() for _ in range(length)]
    with closing(sqlite3.connect(uri, uri=True)) as db:
        events = db.execute("SELECT ns,kind,body FROM events WHERE ns>=? AND ns<? "
                            "AND kind IN ('rx','tx','hello','reply') ORDER BY ns,id",
                            (start*10**9, (start+length)*10**9))
        for ns, kind, body in events:
            row = rows[ns//10**9-start]
            frames = msgpack.unpackb(body, raw=False)
            count(row, kind, frames)
            if kind == "rx" and len(frames) == 2:
                try:
                    header = msgpack.unpackb(frames[0], raw=False, strict_map_key=False)
                    if isinstance(header, dict):
                        signal(row, header.get("diagnostics"))
                except (ValueError, TypeError, msgpack.UnpackException):
                    pass
    return rows
