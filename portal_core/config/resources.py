"""Where data is read from and written to: runs, output, lab-asset and source-scan roots.

Recorded runs and the source scan are read-only inputs; ResourceRoots.writable() refuses paths inside them.
"""
from __future__ import annotations

import os
import re
from dataclasses import dataclass
from pathlib import Path

from portal_core.config.errors import ConfigError, require
from portal_core.config.schema.runtime import DEFAULT_RUNS_ROOT, RuntimeConfig


def display_path(path: Path, root: Path) -> str:
    return path.relative_to(root).as_posix() if path.is_relative_to(root) else path.as_posix()


def relative_asset_path(path: Path, parent: Path) -> str:
    try:
        return './' + Path(os.path.relpath(path, parent)).as_posix()
    except ValueError:  # Windows asset and stage can be on different drives.
        return path.as_posix()


def is_under(path: Path, parent: Path) -> bool:
    return path.is_relative_to(parent)


def _overlap(a: Path, b: Path) -> bool:
    return is_under(a, b) or is_under(b, a)


def resolve_path(root: Path, value: str | Path, key: str) -> Path:
    try:
        p = Path(value)
        require(not p.anchor or p.is_absolute(), key, 'expected an absolute or repository-relative path')
        return (root / p).resolve()
    except (OSError, ValueError, RuntimeError) as exc:
        if isinstance(exc, ConfigError):
            raise
        raise ConfigError(f'{key}: invalid path ({exc})') from exc


@dataclass(frozen=True)
class ResourceRoots:
    repo: Path
    runs: Path
    output: Path
    lab_assets: Path
    source_scan: Path

    @classmethod
    def from_runtime(cls, root: Path, runtime: RuntimeConfig) -> ResourceRoots:
        def resolve(key: str, value: str) -> Path:
            p = resolve_path(root, value, f'runtime.{key}')
            require(not p.exists() or p.is_dir(), f'runtime.{key}', 'expected a directory')
            require(p != Path(p.anchor), f'runtime.{key}', 'must not be a filesystem root')
            return p

        res = cls(root, runs=resolve('runs_root', runtime.runs_root), output=resolve('output_root', runtime.output_root),
                  lab_assets=resolve('lab_assets_root', runtime.lab_assets_root),
                  source_scan=resolve('source_scan_root', runtime.source_scan_root))
        if not res.local_runs:
            require(not _overlap(res.runs, res.output), 'runtime.output_root', 'overlaps the read-only runs root')
            require(not _overlap(res.runs, res.lab_assets), 'runtime.lab_assets_root', 'overlaps the read-only runs root')
        # An environment is ONE directory: the capture in <name>/scan/, the collision meshes in
        # <name>/collision/, the derived splats in <name>/derived/ (2026-12-18). So the scan root and the
        # asset root name the same tree, and the read-only rule cannot be a root-level one any more --
        # writable() enforces it per path instead, refusing any write that lands inside a scan
        # directory. What is still refused here is an asset root STRICTLY inside the scan root, which
        # would make every asset read-only and leave nothing writable at all.
        for role in ('output', 'lab_assets'):
            target = getattr(res, role)
            require(target == res.source_scan or not is_under(target, res.source_scan),
                    f'runtime.{role}_root', 'lies inside the read-only source scan root')
        return res

    @property
    def local_runs(self) -> bool:
        # Keep the original default layout only for this checkout's own runs folder.
        return self.runs == self.output == self.repo / DEFAULT_RUNS_ROOT

    def run_input(self, value: str | Path) -> Path:
        p = Path(value)
        if not p.anchor and p.parts[:1] == (DEFAULT_RUNS_ROOT,):
            relative = Path(*p.parts[1:])
        elif not p.anchor and len(p.parts) == 1:
            relative = p
        else:
            return resolve_path(self.repo, p, 'run input')
        run = resolve_path(self.runs, relative, 'runtime.runs_root')
        recorded = self.output / relative
        return recorded if not run.exists() and (recorded / 'manifest.json').is_file() else run

    # A capture lives in a directory of this name inside an environment; nothing this project writes may
    # land there. Before 2026-12-18 the scan was a tree of its own and the whole root was read-only; now
    # an environment holds the capture and the derived assets side by side, so the rule is about the
    # capture directory itself.
    SCAN_DIR = 'scan'

    def in_scan(self, p: Path) -> bool:
        """Whether a path lies in a capture directory under the scan root (or is one)."""
        if not is_under(p, self.source_scan) and p != self.source_scan:
            return False
        rel = p.relative_to(self.source_scan).parts if p != self.source_scan else ()
        return self.SCAN_DIR in rel or p.name == self.SCAN_DIR

    def writable(self, value: str | Path, *, base: Path | None = None) -> Path:
        p = resolve_path(base or self.repo, value, 'output path')
        require(not self.in_scan(p), str(p), 'lies in a read-only capture (scan) directory')
        if not self.local_runs:
            require(not _overlap(p, self.runs), str(p), 'overlaps the read-only runs root')
        return p

    def result_dir(self, pass_id: str, name: str = '') -> Path:
        require(re.fullmatch(r'[A-Za-z0-9_-]+', pass_id) is not None, 'manifest.pass_id', 'invalid directory name')
        p = self.writable(self.output / pass_id / name)
        require(is_under(p, self.output / pass_id), str(p), 'escapes the pass output directory')
        return p

    def project_output(self, value: str | Path) -> Path:
        # Scene diagnostics historically live in repo-relative preview/ or reports/.
        base = self.repo if self.output == self.repo / DEFAULT_RUNS_ROOT else self.output
        return self.writable(value, base=base)

    def lab_path(self, value: str, key: str) -> Path:
        return self._asset_path(value, self.lab_assets, Path(RuntimeConfig.lab_assets_root).parts, key, write=True)

    def source_path(self, value: str, key: str) -> Path:
        return self._asset_path(value, self.source_scan, Path(RuntimeConfig.source_scan_root).parts, key)

    def _asset_path(self, value: str, base: Path, prefix: tuple[str, ...], key: str, *, write: bool = False) -> Path:
        p = Path(value)
        if p.parts[:len(prefix)] == prefix:
            p = Path(*p.parts[len(prefix):])
        p = resolve_path(base, p, key)
        require(is_under(p, base), key, f'must resolve inside {base}')
        return self.writable(p) if write else p
