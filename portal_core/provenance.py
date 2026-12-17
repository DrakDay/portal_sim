"""Hashes that identify the inputs of a recorded artefact: configuration, generator code, assets.

A run manifest and the frozen cart asset store these so that two artefacts can be told apart later, and so that a
build can see that one of its inputs changed. One definition, because the values are recorded: a hash written by
one module is compared with a hash written by another (the cart asset hash in the scene layer, in every manifest
and in an exported colour reference all have to agree).

Source files are hashed with `text=True`: git may check the same content out with CRLF or with LF, and the
signature must not depend on that. Assets are hashed as the bytes they are.
"""
from __future__ import annotations

import hashlib
from pathlib import Path

SHORT = 16          # hex characters kept where a signature is recorded next to the artefact


def data_sha256(data: bytes, *, length: int | None = None) -> str:
    return hashlib.sha256(data).hexdigest()[:length]


def file_sha256(path, *, text: bool = False, length: int | None = None) -> str:
    """Hash of a file; text=True normalises CRLF to LF first (for sources, never for binary assets)."""
    data = Path(path).read_bytes()
    return data_sha256(data.replace(b'\r\n', b'\n') if text else data, length=length)


def stream_sha256(path) -> str:
    """Same value as file_sha256() for a file too large to hold in memory (the hundreds of MB lab scans)."""
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()
