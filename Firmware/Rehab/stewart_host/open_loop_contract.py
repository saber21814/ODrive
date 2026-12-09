"""Open-loop readback and input guard shared by the transport and its clients."""

from dataclasses import dataclass
from enum import IntEnum
import time


# Python 3.12 on Windows reports monotonic() on a 15.625 ms tick.
now_s = time.perf_counter
IDLE = 1
SYNC_MAX_AGE = 0.250
SINGLE_PEER_POLL_PERIOD = 0.500
SINGLE_BACKGROUND_MAX_AGE = SINGLE_PEER_POLL_PERIOD + SYNC_MAX_AGE
MAX_MOVE_MS = 1_350_000
MAX_MOVE_RAD = 6000
MAX_MOVE_SPEED = 450


class OpenPhase(IntEnum):
    IDLE = 0
    PREPARED = 1
    SCHEDULED = 2
    ACTIVE = 3
    COMPLETE = 4
    STOPPED = 5
    FAULT = 6


QUIESCENT_PHASES = (OpenPhase.IDLE, OpenPhase.COMPLETE, OpenPhase.STOPPED, OpenPhase.FAULT)


def still_readback(row):
    return (row.get("connected") is True and row.get("phase") in QUIESCENT_PHASES
            and row.get("axis_state") == IDLE and row.get("quiescent") is True
            and row.get("armed") is False)


def connection_signature(rows):
    return tuple((row["slot"], row.get("serial"), row.get("connection_generation"), row.get("connected"))
                 for row in sorted(rows, key=lambda row: row["slot"]))


def home_signature(sample):
    return sample.get("home_marked"), sample.get("home_steps"), sample.get("home_faulted")


@dataclass(frozen=True)
class InputGuard:
    job_id: int | None
    connections: tuple
    home: tuple = ()

    def matches(self, sample):
        return (self.job_id == sample["job_id"] and self.connections == connection_signature(sample["boards"])
                and (not self.home or self.home == home_signature(sample)))
