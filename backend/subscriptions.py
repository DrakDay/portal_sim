"""What one browser asked to be sent: which streams, and what to backfill when it changes its mind.

Display only. A subscription decides what travels down one browser's SSE connection. Fusion, recording and device health
are computed from every sample regardless of who is watching (backend/app.py `_on_message` feeds fusion before consulting
the hub).

`classify_frame` says what kind of frame this is (robot, instrument, presentation), and `wants_frame` says whether a
subscription wants it. Use these two everywhere: a second copy of the test without the robot case kept every payload frame
from the robot page.
"""
from __future__ import annotations

# A frame belongs to one of these, and each has its own subscription key.
PRESENTATION, INSTRUMENT_RGB, INSTRUMENT_THERMAL, ROBOT = 'presentation', 'rgb', 'thermal', 'robot'

# Subscription keys a browser may set (POST /api/display). Unchanged by the split.
SUBSCRIPTION_KEYS = frozenset({'presentation', 'scans', 'rgb_streams', 'thermal_streams', 'robot'})


def default_subscriptions() -> dict:
    """Everything on: a browser that never subscribes sees what it always did (backwards compatible).

    `rgb_streams` / `thermal_streams` of None mean "every stream of that kind", which is not the same as
    the empty set: None is the default, the empty set is a browser that asked for none.
    """
    return dict(presentation=True, scans=True, rgb_streams=None, thermal_streams=None, robot=True)


def classify_frame(payload) -> str:
    """Which subscription key gates this frame payload.

    The robot's payload cameras are neither an instrument nor the presentation camera. Before they had
    their own key they fell through to `presentation`, which is why the robot page saw nothing
    (2026-12-18). The order matters: a PTZ frame carries `instrument: True` on the replay path, so
    `robot` must be tested first.
    """
    if not isinstance(payload, dict):
        return PRESENTATION
    if payload.get('robot'):
        return ROBOT
    if payload.get('instrument'):
        return INSTRUMENT_THERMAL if payload.get('kind') == 'thermal' else INSTRUMENT_RGB
    return PRESENTATION


def wants_frame(subs: dict, payload) -> bool:
    """Does this subscription want this frame? The one place that answers it.

    `subs` is the mapping `default_subscriptions` describes. A stream set of None accepts every stream
    of that kind; a stream not in a non-None set is refused.
    """
    role = classify_frame(payload)
    if role == ROBOT:
        return bool(subs['robot'])
    if role == PRESENTATION:
        return bool(subs['presentation'])
    key = 'thermal_streams' if role == INSTRUMENT_THERMAL else 'rgb_streams'
    names = subs[key]
    return names is None or (isinstance(payload, dict) and payload.get('stream') in names)


def wants_event(subs: dict, event: str, payload) -> bool:
    """Does this subscription want this event? Only 'scan' and 'frame' are gated; the rest always go.

    Events outside browser.queues (meta, health, connection, ack, source, profile) are small, rare and
    describe the gateway rather than a sample: a browser that missed one would show stale state with no
    way to notice.
    """
    if event == 'scan':
        return bool(subs['scans'])
    if event == 'frame':
        return wants_frame(subs, payload)
    return True


def frame_probe(stream: str, instrument: bool, kind: str | None = None, *, robot: bool = False) -> dict:
    """A stand-in frame payload for asking `any_wants_frame` before a frame exists.

    The simulator asks the gateway whether anybody wants a stream's pictures before encoding them, so
    the question has to be answerable from the stream's identity alone. `robot` is a parameter rather
    than inferred, because the gateway cannot tell a PTZ stream from an instrument one by name.
    """
    return dict(stream=stream, instrument=bool(instrument), kind=kind, robot=bool(robot))


def validate_subscription_request(sub) -> str | None:
    """Why this `subscriptions` object cannot be applied, or None when it can.

    Returns the message backend/app.py puts in its 400.
    """
    if not isinstance(sub, dict) or not sub:
        return 'subscriptions must be a non-empty JSON object'
    unknown = sorted(set(sub) - SUBSCRIPTION_KEYS)
    if unknown:
        return f'unknown subscription key(s): {", ".join(unknown)}'
    for key in ('presentation', 'scans', 'robot'):
        if key in sub and not isinstance(sub[key], bool):
            return f'subscriptions.{key} must be a boolean'
    for key in ('rgb_streams', 'thermal_streams'):
        names = sub.get(key)
        if names is not None and (not isinstance(names, list) or not all(isinstance(s, str) and s for s in names)):
            return f'subscriptions.{key} must be a list of non-empty strings or null'
    return None


def newly_enabled(key: str, available: list[str], new_subs: dict, previous: dict) -> list[str]:
    """Streams this change turned on, which is what has to be backfilled from the cache.

    A subscription of None means every stream of that kind, so a browser that already had None was
    already receiving all of them and nothing is new. Returns [] in that case rather than the whole
    list, which would re-push frames the browser is holding.
    """
    new, old = new_subs.get(key), previous[key]
    if old is None:
        return []
    return [s for s in (available if new is None else new) if s not in old]
