"""Write docs/FILE_REFERENCE.md: every tracked file of the repository, what it is and how it works.

  python tools/file_reference.py [--check]

What a file is comes from the file itself: a Python module's docstring, a JavaScript file's opening comment, a
document's title. How it works is the file's entry points: the public classes and functions of a module, each with
the first line of its own docstring, and the top-level functions of a script. Configuration and the other files that
have no docstring are described in NOTES below. Tests and assets are listed one line each.

The reference is regenerated, never edited by hand: change the docstring and run this again. --check exits 1 when the
committed reference differs from what would be written now. Reads git (the tracked files) and the files; writes only
docs/FILE_REFERENCE.md. No configuration, no Isaac Sim.
"""
from __future__ import annotations

import argparse
import ast
import warnings
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'docs' / 'FILE_REFERENCE.md'
WHAT_MAX = 520                    # characters of the "what" paragraph before it is cut
HOW_MAX = 10                      # entry points listed per file
METHODS_MAX = 8                   # public methods named per class
SKIP_PREFIXES = ('.claude/',)     # per-machine tool settings, not part of the project

# Sections in reading order: (directory prefix, title, one sentence). A file goes to the longest matching prefix.
SECTIONS = [
    ('', 'Repository root', 'Entry documents and repository settings.'),
    ('docs/', 'docs/', 'The project documents. AGENTS.md says which one records what.'),
    ('config/', 'config/', 'Every parameter, one file per concern, read through portal_core.config.load_config.'),
    ('experiments/', 'experiments/', 'Frozen experiment plans read by evaluation scripts.'),
    ('portal_core/', 'portal_core/', 'Contracts every layer shares: configuration, run layout, sensor formats, live channel, profiler.'),
    ('sim/', 'sim/', 'The Isaac Sim side: scene, recording, the live simulator and the robot.'),
    ('synth/', 'synth/', 'Signal synthesis on the generation side.'),
    ('fusion/', 'fusion/', 'Inference from observations only.'),
    ('orchestration/', 'orchestration/', 'One inspection per pass, as a deterministic state machine.'),
    ('decision/', 'decision/', 'The decision seat and its occupants.'),
    ('evaluation/', 'evaluation/', 'Metrics against truth; the only code that reads truth.'),
    ('backend/', 'backend/', 'The local web backend: gateway, fusion worker, inspection host, HTTP API.'),
    ('frontend/', 'frontend/', 'The static browser viewer (no build step).'),
    ('tools/', 'tools/', 'Operator and diagnostic scripts.'),
    ('tests/', 'tests/', 'Unit, integration, regression and architecture tests; none needs Isaac Sim. One line per file.'),
    ('assets/', 'assets/', 'Scene, cart and environment assets. One line per file.'),
]
COMPACT = ('tests/', 'assets/')

# Files without a docstring of their own.
NOTES = {
    '.gitattributes': 'Which files go through Git LFS (scan and room meshes) and line-ending rules.',
    '.gitignore': 'What git ignores: recordings (runs/), intermediate work (wip/, assets/wip/), per-machine overlays (config/env/local_*.yaml), caches.',
    'AGENTS.md': 'The shared workflow for every coding agent: how to start a task, scope rules, which document records what, review policy.',
    'CLAUDE.md': 'One line that makes Claude Code load AGENTS.md.',
    'README.md': 'What the project is, how the pieces fit, requirements, how to run it, the recorded pass layout, the document map.',
    'docs/AMIP_System_Design_v1.md': 'The frozen system-level design (Chinese): seven modules, the inspection flow, lifecycle, failure handling, validation, MVP. Wins on system boundaries.',
    'docs/PROJECT_SPEC.md': 'Scope, measured geometry, hardware decisions and environment (Chinese). Wins on measured values.',
    'docs/SENSOR_FUSION.md': 'Architecture, interfaces and algorithms as implemented, acceptance criteria, and designs not yet built (marked as such).',
    'docs/PROJECT_STRUCTURE.md': 'Repository layout, module boundaries and dependency rules, stage order, version control.',
    'docs/ENGINEERING_STANDARDS.md': 'Rules for hardcoding, configuration, errors, logging and tests, and the automated checks that enforce them.',
    'docs/DEVELOPER_GUIDE.md': 'How the system works for a new developer: a guided tour, where to start reading, how to debug and extend it.',
    'docs/FUSION_STATE.md': 'Current status on one page (Chinese): what is verified with which evidence, blockers, next action. Rewritten in place.',
    'docs/IMPLEMENTATION_PLAN.md': 'The one to-do list (Chinese): work items in order, the check that proves each, decisions the user owes.',
    'docs/FUSION_LOG.md': 'Dated session log, newest first, append only: commands, numbers, changed paths.',
    'docs/FILE_REFERENCE.md': 'This file: every tracked file, what it is and how it works. Generated by tools/file_reference.py.',
    'docs/archive/FUSION_LOG_2026_12_11_16.md': 'The session log of 2026-12-11 to 2026-12-16, moved out of FUSION_LOG.md.',
    'docs/archive/RESTRUCTURE_PATH_MAP_2026_12_17.md': 'Old to new paths of the 2026-12-17 repository restructure.',
    'config/runtime.yaml': 'Project overrides of the runtime keys (paths, ports, seed, profiling); empty when the schema defaults apply. PORTAL_SIM_<KEY> environment variables override it.',
    'config/env/fast_smoke.yaml': 'Overlay for quick probes (PORTAL_SIM_ENV=fast_smoke): shorter pass, fewer instruments, camera rendering paused after the seal.',
    'config/env/robot.yaml': 'Overlay for robot-only probes (PORTAL_SIM_ENV=robot).',
    'config/fusion/fusion.yaml': 'Fusion parameters: LiDAR segmentation, motion and accumulation, RGB colouring, thermal mapping and hotspots, nominal parts, acoustic beamforming, decision rules, compute backend.',
    'config/fusion/evaluation.yaml': 'Evaluation settings: tolerances and percentiles of the accuracy reports.',
    'config/fusion/hit_classes.yaml': 'How LiDAR hit prims are grouped into classes (room, portal, cart, rails, housings) for the M1 evaluation.',
    'config/inspection/inspection.yaml': 'Inspection limits: missions per pass, decision rounds and timeouts, perception catch-up, gap thresholds, the agent model and timeout, where reports go.',
    'config/platforms/robot.yaml': 'The inspection robot: dock, waypoints with PTZ aims and covers, mission tolerances and timeouts, who decides on dispatch (mission.trigger), gait physics.',
    'config/scene/lab_room.yaml': 'The lab room: the cleaned 3DGS background, the unified collision mesh and its groups, room lights.',
    'config/scene/portal.yaml': 'Measured gantry and track geometry: rails, posts, beam, cart envelope and clearance.',
    'config/scene/scene.yaml': 'Stage layout: prim paths of every part, the output scene file, stage loading.',
    'config/scene/scene_calibration.json': 'Calibration of the built scene (sensor poses and intrinsics) written by the scene build and used in live mode.',
    'config/sensors/sensors.yaml': 'The shared sensor registry: frame conventions, camera defaults, side mounting, the list of instrument instances, the common video encoding preset.',
    'config/sensors/rgb.yaml': 'The three Basler RGB cameras: model, lenses, resolution, rate, mounts, distortion, video.',
    'config/sensors/thermal.yaml': 'The two FLIR A70 thermal cameras: model, resolution, rate, NETD, synthesis, recording, preview palette.',
    'config/sensors/lidar.yaml': 'The two Ouster OS0 LiDARs: model, channels, rotation rate, mounts, simulated variant.',
    'config/sensors/acoustic.yaml': 'The two acoustic arrays (placeholder): microphone layout, sample rate, block size, mounts.',
    'config/sensors/ptz.yaml': "The robot's PTZ payload: RGB and thermal camera, mount on the body, zoom range, videos and previews.",
    'config/sensors/capture.yaml': 'The pass plan (speed, start and end, warm-up, injected faults), timeline rate, LiDAR return processing, recording IO, the seal, which modalities are captured.',
    'config/sensors/temperatures.yaml': 'Generation side only: part temperatures and emissivities, thermal fault types and ranges (placeholders).',
    'config/sensors/sounds.yaml': 'Generation side only: rolling noise, sound fault types, levels and bands, background noise (placeholders).',
    'config/subjects/cart_model.yaml': 'The editable cart model: wheels, axles, bearings, frame, materials, measured from the scan.',
    'config/subjects/cart_validation.yaml': 'How the built cart is validated against the scan (masks, tolerances).',
    'config/ui/presentation.yaml': 'The presentation camera (not an instrument): presets, resolution, live frame rate, JPEG quality.',
    'config/ui/viewer.yaml': 'Viewer and gateway settings: status rate, point budgets, replay speeds, simulator launch, performance page, display layers, colour ranges, view presets.',
    'experiments/icp_comparison.yaml': 'Plan of the LiDAR registration benchmark against KISS-ICP and small_gicp (evaluation/icp_benchmark.py).',
    'experiments/timing_robustness.yaml': 'Plan of the timing perturbation replay (evaluation/timing_robustness.py): offsets, jitter, loss and delivery cases.',
    'frontend/index.html': 'The single page: the rail of pages, one container per page, the time bar, and the scripts in load order.',
    'frontend/style.css': 'All styles of the viewer, light and dark, grouped by page.',
    'tools/waypoint_picker.html': 'A static page for picking robot waypoints and the dock on the measured floor plan (with tools/export_layout.py).',
}


def tracked() -> list[str]:
    out = subprocess.run(['git', 'ls-files'], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    return sorted(p for p in out.splitlines() if p and not p.startswith(SKIP_PREFIXES))


def first_paragraph(text: str) -> str:
    para = re.split(r'\n\s*\n', text.strip(), maxsplit=1)[0]
    para = ' '.join(line.strip() for line in para.splitlines())
    return para if len(para) <= WHAT_MAX else para[:WHAT_MAX].rsplit(' ', 1)[0] + ' …'


def first_line(text: str | None) -> str:
    return '' if not text else first_paragraph(text).split('. ')[0].rstrip('.')


def python_entry(path: Path) -> tuple[str, list[str]]:
    with warnings.catch_warnings():               # a module's own escape-sequence warnings are not ours to report
        warnings.simplefilter('ignore', SyntaxWarning)
        tree = ast.parse(path.read_text(encoding='utf-8'))
    what = first_paragraph(ast.get_docstring(tree) or '')
    how = []
    for node in tree.body:
        if isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and not node.name.startswith('_'):
            kind = 'class' if isinstance(node, ast.ClassDef) else 'def'
            line = first_line(ast.get_docstring(node))
            entry = f'`{kind} {node.name}`' + (f': {line}' if line else '')
            if kind == 'class':
                methods = [f'`{m.name}`' for m in node.body if isinstance(m, (ast.FunctionDef, ast.AsyncFunctionDef))
                           and not m.name.startswith('_')]
                if methods:
                    entry += f" (methods {', '.join(methods[:METHODS_MAX])}{', …' if len(methods) > METHODS_MAX else ''})"
            how.append(entry)
    return what, how


def js_entry(path: Path) -> tuple[str, list[str]]:
    lines = path.read_text(encoding='utf-8').splitlines()
    head = []
    for line in lines:
        if line.startswith('//'):
            head.append(line[2:].strip())
        elif head or line.strip() in ("'use strict';", ''):
            if head:
                break
        else:
            break
    names = []
    for line in lines:
        m = re.match(r'(?:async\s+)?function\s+([A-Za-z_]\w*)\s*\(|const\s+([A-Z]\w*)\s*=\s*\(\(\)\s*=>', line)
        if m:
            names.append(f'`{m[1] or m[2]}`')
    return first_paragraph(' '.join(head)), names


def doc_title(path: Path) -> str:
    for line in path.read_text(encoding='utf-8').splitlines():
        if line.startswith('# '):
            return line[2:].strip()
    return ''


def describe(rel: str) -> tuple[str, list[str]]:
    path = ROOT / rel
    if rel in NOTES:
        return NOTES[rel], []
    if rel.endswith('.py'):
        return python_entry(path)
    if rel.endswith('.js'):
        return js_entry(path)
    if rel.endswith('.md'):
        return doc_title(path), []
    return '', []


def section_of(rel: str) -> str:
    return max((p for p, _, _ in SECTIONS if rel.startswith(p)), key=len)


def render(files: list[str]) -> str:
    groups = defaultdict(list)
    for rel in files:
        groups[section_of(rel)].append(rel)
    out = ['# File reference | Rail Cart Inspection Portal', '',
           'Every tracked file: what it is and how it works. **Generated by `tools/file_reference.py` from the files '
           'themselves; do not edit by hand.** Change a module docstring (or the notes in the tool) and run '
           '`python tools/file_reference.py` again.', '',
           '"What" is the file\'s own summary. "How" lists its entry points: public classes and functions with the '
           'first line of their docstring. For how the pieces work together read '
           '[DEVELOPER_GUIDE.md](DEVELOPER_GUIDE.md); for layout and dependency rules '
           '[PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md).', '',
           f'{len(files)} files.', '', '## Contents', '']
    out += [f'- [{title}](#{re.sub(r"[^a-z0-9 _-]", "", title.lower()).replace(" ", "-")}) ({len(groups[p])})'
            for p, title, _ in SECTIONS if groups.get(p)]
    for prefix, title, sentence in SECTIONS:
        rels = groups.get(prefix)
        if not rels:
            continue
        out += ['', f'## {title}', '', sentence, '']
        if prefix in COMPACT:
            sub = defaultdict(list)
            for rel in rels:
                sub[str(Path(rel).parent).replace('\\', '/')].append(rel)
            for folder in sorted(sub):
                out += [f'**{folder}/**', '']
                for rel in sub[folder]:
                    what, _ = describe(rel)
                    out.append(f'- `{Path(rel).name}`' + (f': {first_line(what)}' if what else ''))
                out.append('')
            continue
        for rel in rels:
            what, how = describe(rel)
            out += [f'### `{rel}`', '']
            out += [f'**What.** {what}' if what else '**What.** (no summary in the file)', '']
            if how:
                shown = how[:HOW_MAX]
                more = len(how) - len(shown)
                out += ['**How.** ' + '; '.join(shown) + (f'; and {more} more.' if more else '.'), '']
    return '\n'.join(out).rstrip() + '\n'


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true', help='exit 1 when docs/FILE_REFERENCE.md is out of date')
    a = ap.parse_args(argv)
    text = render(tracked())
    if a.check:
        current = OUT.read_text(encoding='utf-8') if OUT.exists() else ''
        if current != text:
            print(f'{OUT.relative_to(ROOT)} is out of date: run python tools/file_reference.py')
            return 1
        print('up to date')
        return 0
    OUT.write_text(text, encoding='utf-8', newline='\n')
    print(f'wrote {OUT.relative_to(ROOT)}: {len(text.splitlines())} lines')
    return 0


if __name__ == '__main__':
    sys.exit(main())
