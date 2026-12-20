"""frontend/index.html: every script is loaded once and in a working order; pages and options exist."""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import unittest

from portal_core.profiling import live_stats as pl
from tests.fixtures.repository import ROOT


FRONTEND = ROOT / 'frontend'


def script_sources() -> list[str]:
    html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
    return re.findall(r'<script src="([^"]+)"></script>', html)


class ScriptReferences(unittest.TestCase):
    def test_every_script_is_referenced_exactly_once_and_exists(self):
        sources = script_sources()
        self.assertTrue(sources)
        self.assertTrue(all(s.startswith('/frontend/') for s in sources), sources)
        referenced = [s[len('/frontend/'):] for s in sources]
        self.assertEqual(len(referenced), len(set(referenced)), 'a script is loaded twice')
        on_disk = sorted(p.relative_to(FRONTEND).as_posix() for p in FRONTEND.rglob('*.js'))
        self.assertEqual(sorted(referenced), on_disk, 'index.html and frontend/**/*.js disagree')

    def test_order_is_logic_then_the_rest_then_the_entry(self):
        referenced = [s[len('/frontend/'):] for s in script_sources()]
        self.assertEqual(referenced[-1], 'app.js')                       # the entry script starts the application
        logic = [i for i, s in enumerate(referenced) if s.startswith('logic/')]
        self.assertEqual(logic, list(range(len(logic))), 'pure logic modules load first')
        self.assertLess(referenced.index('shell/state.js'), min(i for i, s in enumerate(referenced) if s.startswith('pages/')))

    def test_pure_logic_modules_touch_no_dom(self):
        for path in sorted((FRONTEND / 'logic').glob('*.js')):
            text = path.read_text(encoding='utf-8')
            self.assertNotRegex(text, r'\bdocument\.|\bwindow\.|getElementById', path.name)
            self.assertIn("typeof module !== 'undefined'", text, f'{path.name} is loaded by the Node unit tests')


LOAD_SCRIPT = r"""
const vm = require('vm'), fs = require('fs'), path = require('path');
const [root, files] = [process.argv[1], JSON.parse(process.argv[2])];
// Every DOM object is one callable, constructible stub; awaiting it resolves at once.
const stub = new Proxy(function () {}, {
  get: (t, k) => (k === Symbol.toPrimitive ? () => '' : k === 'then' ? undefined : stub),
  apply: () => stub, construct: () => stub, set: () => true,
});
const sandbox = {
  document: stub, navigator: stub, localStorage: stub, performance: { now: () => 0 }, console,
  location: { hash: '', reload() {} }, devicePixelRatio: 1, innerWidth: 1600, innerHeight: 1000,
  addEventListener() {}, removeEventListener() {}, requestAnimationFrame: () => 0, cancelAnimationFrame() {},
  setTimeout: () => 0, clearTimeout() {}, setInterval: () => 0, clearInterval() {},
  fetch: () => new Promise(() => {}),              // startup waits here: only load-time code runs
  EventSource: stub, Image: stub, ResizeObserver: stub, atob: s => Buffer.from(s, 'base64').toString('binary'),
};
sandbox.window = sandbox;
const ctx = vm.createContext(sandbox);
const out = { loaded: [], error: null };
for (const f of files) {
  try {
    vm.runInContext(fs.readFileSync(path.join(root, f), 'utf8'), ctx, { filename: f });
    out.loaded.push(f);
  } catch (e) {
    out.error = `${f}: ${e && e.stack ? e.stack.split('\n').slice(0, 3).join(' | ') : e}`;
    break;
  }
}
if (!out.error) {
  out.renderers = vm.runInContext(
    "['renderTop','renderTimeline','renderSide','renderStage','renderSensors','renderPerf','renderRobot'].filter(n => typeof globalThis[n] !== 'function')", ctx);
  out.state = vm.runInContext("typeof S === 'object' && typeof schedule === 'function'", ctx);
}
console.log(JSON.stringify(out));
"""


class ScriptsLoadInOrder(unittest.TestCase):
    def test_scripts_load_in_index_order_without_error(self):
        node = shutil.which('node')
        if node is None:
            self.skipTest('node is not on PATH: frontend scripts not executed')
        files = [s[len('/frontend/'):] for s in script_sources()]
        proc = subprocess.run([node, '-e', LOAD_SCRIPT, str(FRONTEND), json.dumps(files)], capture_output=True, text=True,
                              encoding='utf-8', errors='replace', timeout=120)
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        result = json.loads(proc.stdout.strip().splitlines()[-1])
        self.assertIsNone(result['error'], result['error'])
        self.assertEqual(result['loaded'], files)
        self.assertEqual(result['renderers'], [], 'a render function of the scheduler is not defined')
        self.assertTrue(result['state'])


class RobotPageWiring(unittest.TestCase):
    """The robot page has to be wired in four places at once, and a half-registered page is silent.

    A tab with no container, or a container with no render target, shows an empty screen rather than an
    error, so the pieces are pinned together here.
    """

    def test_tab_container_script_and_render_target_all_exist(self):
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        for needle in ('data-page="robot"', 'id="page-robot"', 'id="robot-map"', 'id="robot-views"',
                       'id="robot-mission"', 'id="robot-payload"', '/frontend/pages/robot_page.js'):
            self.assertIn(needle, html)
        nav = (FRONTEND / 'shell' / 'navigation.js').read_text(encoding='utf-8')
        self.assertIn("$('page-robot').hidden", nav, 'the page is never shown or hidden')
        self.assertIn("'robot'", nav, 'the hash never selects the page')
        state = (FRONTEND / 'shell' / 'state.js').read_text(encoding='utf-8')
        self.assertIn('renderRobot()', state, 'the page is never rendered')
        self.assertIn("'robot'", state, 'the page is never scheduled for render')
        page = (FRONTEND / 'pages' / 'robot_page.js').read_text(encoding='utf-8')
        self.assertIn('function renderRobot()', page)

    def test_the_dispatch_control_is_wired_to_the_mission_command(self):
        """Dispatch is manual by design: the simulator's alerts go to the operator's AI agent, and the
        agent decides whether to send the robot, so the simulator never dispatches on its own alert."""
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        self.assertIn('id="btn-mission"', html)
        self.assertIn('id="mission-save"', html)
        page = (FRONTEND / 'pages' / 'robot_page.js').read_text(encoding='utf-8')
        self.assertIn("send('mission'", page, 'the button never sends the command')
        self.assertIn('mission-save', page, 'the save choice never reaches the command')
        # Saving is opt-in for a mission as it is for a pass.
        self.assertIn('save: !!save', page)

    def test_the_robot_is_not_listed_among_the_nine_instruments(self):
        """It is an actuator that reacts to an alert, not a sensor that records every pass; the sensors
        page must not grow a tile for it."""
        sensors = (FRONTEND / 'pages' / 'sensors_page.js').read_text(encoding='utf-8')
        self.assertNotIn('ptz_rgb', sensors)
        self.assertNotIn('ptz_thermal', sensors)


class ViewerPageWiring(unittest.TestCase):
    def test_page_and_option_exist(self):
        html = (ROOT / 'frontend' / 'index.html').read_text(encoding='utf-8')
        for needle in ('data-page="perf"', 'id="page-perf"', 'id="perf-chart"', 'id="opt-profile"',
                       '/frontend/logic/perf_logic.js', '/frontend/pages/perf_page.js',
                       'id="perf-mode"', 'id="hist-list"', 'id="hist-chart"', 'id="hist-compare"', 'id="hist-trace"'):
            self.assertIn(needle, html)
        self.assertIn("on('profile'", (ROOT / 'frontend' / 'app.js').read_text(encoding='utf-8'))   # the event is wired
        # The labels moved to pages/perf_tables.js with Commit 5.2 (2026-12-20); both display modes of
        # the page render the same tables from them, so they are read together here.
        js = ''.join((ROOT / 'frontend' / p).read_text(encoding='utf-8')
                     for p in ('pages/perf_page.js', 'pages/perf_tables.js', 'render/stack_chart.js'))
        css = (ROOT / 'frontend' / 'style.css').read_text(encoding='utf-8')
        # both charts must be sized by their wrapper: a canvas sized by its device-pixel backing store grows on every
        # redraw on a scaled display (user report 2026-12-16, history chart covering the tables)
        self.assertRegex(css, r'#perf-chart,\s*#hist-chart\s*\{[^}]*position:\s*absolute[^}]*width:\s*100%[^}]*height:\s*100%')
        for key in pl.STACK_KEYS:                      # every part has a display label
            self.assertIn(f"'{key}'" if '.' in key else f'{key}:', js)


class Commit51Fixes(unittest.TestCase):
    """The real defects Commit 5.1 fixed (2026-12-20), each pinned where it can be checked statically.

    These are contracts between the frontend and names defined in Python: a mount literal, the fields of
    a frame payload, the config keys /api/config carries. A rename on the Python side must break a test
    here rather than silently stop matching in the browser, which is exactly how each one got in.
    """

    def source(self, *parts):
        return (FRONTEND.joinpath(*parts)).read_text(encoding='utf-8')

    def code(self, *parts):
        """The file without its // comments: a name may be DISCUSSED in a comment (each of these fixes
        records the value it replaced) without being used."""
        return re.sub(r'(?m)^\s*//.*$|(?<![:\w])//.*$', '', self.source(*parts))

    def test_the_beam_mount_is_the_name_the_schema_defines(self):
        """`inst.mount === 'beam_center'` was never true -- no such mount exists -- so rgb_top, the only
        beam-mounted instrument, was drawn at the side cameras' image-plane depth."""
        from portal_core.config.schema.sensors import SUPPORTED_MOUNTS
        overlays = self.code('render', 'stage_overlays.js')
        self.assertIn("inst.mount === 'beam_underside'", overlays)
        for path in sorted(FRONTEND.rglob('*.js')):
            stripped = re.sub(r'(?m)^\s*//.*$|(?<![:\w])//.*$', '', path.read_text(encoding='utf-8'))
            self.assertNotIn('beam_center', stripped, path.name)
        self.assertIn('beam_underside', SUPPORTED_MOUNTS, 'the schema no longer defines this mount')
        # And it is still the mount that places the top camera, which is what the branch is for.
        self.assertIn('rgb', SUPPORTED_MOUNTS['beam_underside'])

    def test_no_renderer_parses_a_css_colour_back_into_numbers(self):
        """Projection answers with the [r, g, b] triple (rangeToRgb / intensityToRgb). Building the CSS
        string and re-parsing it with a regular expression cost a match per point of every scan."""
        for parts in (('render', 'stage3d.js'), ('pages', 'sensors_page.js'), ('render', 'pointcloud_view.js')):
            text = self.code(*parts)
            self.assertNotRegex(text, r'colorBy\w+\([^)]*\)\s*\.match', '/'.join(parts))
            self.assertNotIn(r'.match(/\d+/g)', text, '/'.join(parts))

    def test_the_robot_page_reads_the_frame_fields_the_gateway_sends(self):
        """waypoint_id and saved are TOP-LEVEL fields of a frame payload: backend/state.py
        _build_frame_payload spreads the live channel's entry into it. The page read got.entry.*, an
        object the payload never has, so the caption never named the inspection point."""
        page = self.code('pages', 'robot_page.js')
        self.assertIn('got.waypoint_id', page)
        self.assertIn('got.saved', page)
        self.assertNotIn('got.entry', page, 'a frame payload has no entry object')

    def test_the_robot_page_renders_its_tiles_from_configuration(self):
        """The heads come from /api/config robot.ptz.streams (backend/client_config.py _ptz_streams), so
        a disabled head draws no tile and a third one needs no change here."""
        page = self.code('pages', 'robot_page.js')
        self.assertIn('r.ptz.streams', page)
        self.assertNotIn("'ptz_rgb'", page, 'the stream names are configuration, not literals here')
        self.assertNotIn("'ptz_thermal'", page)
        # The payload tiles are built once and updated in place: rebuilding the <img> made it blink.
        self.assertIn('createElement', page)
        self.assertNotRegex(page, r"\$\('robot-views'\)[\s\S]{0,400}innerHTML\s*=\s*ptzStreams")

    def test_the_robot_page_invents_no_measured_geometry(self):
        """The usable rail span and the cart width are measured values /api/config carries; the page used
        to fall back to [-1.3, 1.3] and 0.914, which draw a plausible-looking map from a guess."""
        page = self.code('pages', 'robot_page.js')
        self.assertNotIn('1.3]', page, 'the usable rail span is measured; /api/config carries it')
        self.assertNotIn('0.914', page, 'the cart width is measured; /api/config carries it')
        self.assertIn('portalGeometry()', page)

    def test_every_config_path_named_in_the_frontend_exists(self):
        """A path shown to the user has to be one they can open: index.html named config/temperatures.yaml
        and robot_page.js named config/env/robot.yaml for the switch that lives in config/platforms/."""
        paths = set()
        for path in sorted(FRONTEND.rglob('*')):
            if path.suffix not in ('.js', '.html'):
                continue
            paths |= set(re.findall(r'config/[A-Za-z0-9_./]*\.yaml', path.read_text(encoding='utf-8')))
        self.assertTrue(paths)
        missing = sorted(p for p in paths if not (ROOT / p).is_file())
        self.assertEqual(missing, [], 'the frontend names config files that do not exist')

    def test_every_page_has_a_keyboard_shortcut_in_tab_order(self):
        """The robot page had none. [USER 2026-12-20]: the keys follow the order of the tabs."""
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        tabs = re.findall(r'<a href="#(\w+)" data-page="\w+"', html)
        app = (FRONTEND / 'app.js').read_text(encoding='utf-8')
        keys = re.findall(r"e\.key === '(\d)'\) location\.hash = '#(\w+)'", app)
        self.assertEqual([page for _, page in keys], tabs, 'the shortcuts are not the tab order')
        self.assertEqual([k for k, _ in keys], [str(i + 1) for i in range(len(tabs))])


class ModuleBoundaries(unittest.TestCase):
    """Which frontend file may use a name another one defines (Commit 5.2, 2026-12-20).

    These are classic scripts in one global scope: nothing enforces a boundary, so a page can call a
    function another page happens to define and it works -- until the two are loaded in the other order,
    or one of them is not loaded at all. Two such calls existed: pages/fusion_page.js reached into
    pages/sensors_page.js for the point-budget control, and render/stage_overlays.js (the fusion page's
    3D stage) reached in for `scanColours`.
    """

    LAYER = ('logic/', 'render/', 'shell/', 'pages/')

    def scripts(self):
        return [s[len('/frontend/'):] for s in script_sources()]

    def defined_in(self):
        """{name: file} for every top-level binding, in index.html load order."""
        out = {}
        for f in self.scripts():
            src = (FRONTEND / f).read_text(encoding='utf-8')
            for m in re.finditer(r'^(?:const|let|var|function|class)\s+([A-Za-z_$][\w$]*)', src, re.M):
                out.setdefault(m.group(1), f)
        return out

    def uses(self, path, defined):
        """Names `path` uses that another file defines.

        Comments and strings are removed, and so is anything `path` binds itself at any depth -- a local
        `const`, a function parameter or a destructured field that happens to share a name with a
        shell-level helper is not a dependency on it (logic/thermal.js has a local `partLabel`,
        logic/fusion_logic.js has parameters named health and simState).
        """
        src = (FRONTEND / path).read_text(encoding='utf-8')
        src = re.sub(r'(?m)^\s*//.*$|(?<![:\w])//.*$', '', src)       # comments
        src = re.sub(r'`(?:[^`\\]|\\.)*`|\'(?:[^\'\\]|\\.)*\'|"(?:[^"\\]|\\.)*"', '""', src)   # strings
        own = set()
        for m in re.finditer(r'\b(?:const|let|var|function|class)\s+([A-Za-z_$][\w$]*)', src):
            own.add(m.group(1))
        for m in re.finditer(r'\b(?:const|let|var)\s*[\[{]([^\]}]*)[\]}]', src):   # destructuring
            own |= {n.strip().split(':')[-1].strip() for n in m.group(1).split(',') if n.strip()}
        # Parameter lists, including the object-method shorthand (`isCurrent(S, ev) {` in
        # logic/acquisition.js, whose first parameter is named S like the shell's state object).
        for m in re.finditer(r'(?:function\s*|\b[A-Za-z_$][\w$]*\s*)\(([^)]*)\)\s*(?:=>|\{)', src):
            own |= {re.sub(r'\s*=.*', '', n).strip().lstrip('.') for n in m.group(1).split(',') if n.strip()}
        for m in re.finditer(r'\b([A-Za-z_$][\w$]*)\s*=>', src):                   # single-arg arrow
            own.add(m.group(1))
        # A property access (`o.isReplay`) or a key (`{ isReplay: ... }`) is not a reference to a
        # same-named function in another file.
        return {m.group(1) for m in re.finditer(r'(?<![.\w$])([A-Za-z_$][\w$]*)\b(?!\s*:)', src)
                if m.group(1) in defined and defined[m.group(1)] != path and m.group(1) not in own}

    def test_no_page_calls_into_another_page(self):
        """A page may use its own helper module; it may not reach into a sibling page."""
        defined = self.defined_in()
        pages = {'fusion_page.js', 'sensors_page.js', 'robot_page.js', 'perf_page.js'}
        offences = []
        for path in self.scripts():
            if not path.startswith('pages/'):
                continue
            for name in sorted(self.uses(path, defined)):
                src = defined[name]
                if src.startswith('pages/') and src.rsplit('/', 1)[1] in pages and src != path:
                    offences.append(f'{path} uses {name} from {src}')
        self.assertEqual(offences, [], 'a page reaches into another page')

    def test_no_renderer_or_logic_module_reaches_into_a_page(self):
        """render/ and logic/ are below pages/: a renderer that needs a page's function has the
        function in the wrong place (render/stage_overlays.js and scanColours, 2026-12-20)."""
        defined = self.defined_in()
        offences = []
        for path in self.scripts():
            if not (path.startswith('render/') or path.startswith('logic/')):
                continue
            for name in sorted(self.uses(path, defined)):
                if defined[name].startswith('pages/'):
                    offences.append(f'{path} uses {name} from {defined[name]}')
        self.assertEqual(offences, [], 'a module below pages/ depends on a page')

    def test_pure_logic_modules_depend_only_on_each_other(self):
        """logic/ is the bottom layer: it may not use anything a render, shell or page file defines."""
        defined = self.defined_in()
        offences = []
        for path in self.scripts():
            if not path.startswith('logic/'):
                continue
            for name in sorted(self.uses(path, defined)):
                if not defined[name].startswith('logic/'):
                    offences.append(f'{path} uses {name} from {defined[name]}')
        self.assertEqual(offences, [], 'a pure logic module depends on a layer above it')

    # Not a style rule, and not a target to split towards: a file is too long when two unrelated changes
    # have to be made in the same place, which is why stage3d.js (660 lines holding the WebGL cloud,
    # every overlay, the camera controls and the pointer handling) and perf_page.js (450, holding its
    # labels, tables, chart and page frame) were split. logic/fusion_logic.js and logic/projection.js
    # are each one subject -- the layer state machine, and the camera model that must match
    # portal_core/calibration/pinhole.py function for function -- and are left whole on purpose
    # ([USER 2026-12-19], on sim/liveview/session.py: do not force a split to hit a line count).
    LINE_CAP = 500

    def test_no_file_grows_back_into_a_catch_all(self):
        too_long = {p.relative_to(FRONTEND).as_posix(): len(p.read_text(encoding='utf-8').splitlines())
                    for p in sorted(FRONTEND.rglob('*.js'))
                    if len(p.read_text(encoding='utf-8').splitlines()) > self.LINE_CAP}
        self.assertEqual(too_long, {})

    def test_the_files_commit_5_2_split_stayed_split(self):
        """Each of these was carved out of a file that did several unrelated jobs; a later change that
        folds one back in should fail here rather than quietly rebuild the catch-all."""
        for path in ('render/primitives.js', 'render/gl_cloud.js', 'render/stage_overlays.js',
                     'render/stage_input.js', 'render/stack_chart.js', 'logic/display_config.js',
                     'logic/thermal.js', 'logic/layers.js', 'pages/perf_tables.js',
                     'pages/sensor_renderers.js', 'shell/controls.js'):
            self.assertTrue((FRONTEND / path).is_file(), path)
            self.assertIn(f'/frontend/{path}', (FRONTEND / 'index.html').read_text(encoding='utf-8'), path)

    def test_the_viewer_loads_no_external_resource(self):
        """It is served by the gateway on a loopback port and must work with no network at all."""
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        for attr in re.findall(r'(?:src|href)="([^"]+)"', html):
            self.assertFalse(attr.startswith(('http://', 'https://', '//')), attr)
        for path in sorted(FRONTEND.rglob('*.js')):
            text = path.read_text(encoding='utf-8')
            self.assertNotRegex(text, r'''import\s+.*\sfrom\s+['"]''', path.name)
            self.assertNotIn('cdn.', text, path.name)
