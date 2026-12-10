"""Wall-clock timestamps with elapsed seconds from a monotonic clock."""

import time
from datetime import datetime, timezone


def utc_now():
    return datetime.now(timezone.utc)


def local_now():
    return datetime.now().astimezone()


def start(now=local_now):
    return now().isoformat(timespec="seconds"), time.monotonic()


def finish(started=None, now=local_now):
    if started is None:
        return {"clock": "wall", "started_at": None, "finished_at": None,
                "duration_sec": None}
    started_at, tick = started
    return {"clock": "wall", "started_at": started_at,
            "finished_at": now().isoformat(timespec="seconds"),
            "duration_sec": time.monotonic() - tick}
