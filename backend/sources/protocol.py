"""What the gateway requires of a message source, and the messages both sources put on the wire.

A source is live (`backend/sources/live.py`) or a recorded pass (`backend/sources/replay.py`). The
gateway holds exactly one and never asks which it is: it calls `start`, `control` and `close`, and
receives messages through the callback it passed in. Commit 4.1 (2026-12-20) wrote the contract down,
and moved the message builders here so the two sources cannot drift in the shape of what they send --
the replay path built frame and scan messages inline in `_run` with a branch per modality.

Message types, all carrying `received_wall` and the acquisition identity they were produced under:
  meta    a new acquisition: the manifest, generation and epoch
  scan    one LiDAR revolution: stream, entry, points
  frame   one picture: entry (which names its stream and kind), JPEG bytes
  audio   one acoustic block: stream, entry, samples (channels x samples, float32 Pa)
  status  the source's own state, rate and progress
"""
from __future__ import annotations

import time
from typing import Protocol, runtime_checkable

from portal_core.live import acquisition
from portal_core.live.control import Command, ack


@runtime_checkable
class MessageSource(Protocol):
    """A live or recorded source of live-channel messages, as `backend/app.py` uses it."""

    def start(self) -> None:
        """Begin delivering messages through the on_message callback given at construction."""

    def control(self, cmd: str, args: dict, request_id: str) -> dict:
        """Apply one browser command, returning its ack (never raising for a rejected command)."""

    def close(self) -> None:
        """Stop delivering and release the source's threads and sockets."""


def meta_message(manifest: dict, generation: str, epoch: int, *, wall: float | None = None) -> dict:
    now = time.time() if wall is None else wall
    return dict(type='meta', meta=manifest, epoch=epoch, generation=generation,
                acq=acquisition(generation, epoch), received_wall=now)


def scan_message(stream: str, entry: dict, points, generation: str, epoch: int, *, wall: float) -> dict:
    return dict(type='scan', acq=acquisition(generation, epoch), stream=stream, entry=entry,
                points=points, received_wall=wall, published_wall=wall)


def frame_message(entry: dict, jpeg: bytes, generation: str, epoch: int, *, wall: float) -> dict:
    """One picture. `entry` names the stream and carries whatever that modality records about it."""
    return dict(type='frame', acq=acquisition(generation, epoch), entry=entry, jpeg=jpeg,
                received_wall=wall, published_wall=wall)


def audio_message(stream: str, entry: dict, samples, generation: str, epoch: int, *, wall: float) -> dict:
    return dict(type='audio', acq=acquisition(generation, epoch), stream=stream, entry=entry,
                samples=samples, received_wall=wall, published_wall=wall)


def status_message(status: dict, *, wall: float | None = None) -> dict:
    now = time.time() if wall is None else wall
    return dict(type='status', status=status, received_wall=now, published_wall=now)


def rejected_ack(cmd: str, request_id: str, error: str, *, state=None, epoch=None, pass_id=None) -> dict:
    """An ack for a command a source refuses outright, with no state to report.

    `LiveLink` hand-built this dict for the replay-only commands; the fields and their order are the
    ones `ack()` produces, so the browser sees no difference.
    """
    return ack(Command(request_id, cmd, {}), ok=False, state=state, epoch=epoch, pass_id=pass_id, error=error)
