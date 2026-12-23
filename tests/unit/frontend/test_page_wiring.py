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
  document: stub, navigator: stub, localStorage: stub, sessionStorage: stub, matchMedia: stub, getComputedStyle: stub, performance: { now: () => 0 }, console,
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
    "['renderRail','renderTimebar','renderStage','paintFeeds',...Object.keys(PAGES).map(p => 'render' + p[0].toUpperCase() + p.slice(1))].filter(n => typeof globalThis[n] !== 'function')", ctx);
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


class EveryPageIsWired(unittest.TestCase):
    """A page is wired in three places: its link, its container, its render function. A half-registered page shows an empty
    screen and no error, so the three are compared here."""

    def test_links_containers_and_render_functions_agree(self):
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        state = (FRONTEND / 'shell' / 'state.js').read_text(encoding='utf-8')
        containers = re.findall(r'<main class="pg[^"]*" id="page-(\w+)"', html)
        table = re.search(r'const PAGES = \{(.*?)\};', state, re.S).group(1)
        rendered = dict(re.findall(r'(?:^|[\s,{])(\w+): (?:\(\) => )?(render\w+)', table))
        self.assertEqual(sorted(containers), sorted(rendered))
        links = re.findall(r'<a href="#(\w+)" data-page="(\w+)"', html)
        self.assertTrue(all(a == b for a, b in links), links)
        self.assertEqual(sorted([a for a, _ in links] + ['new']), sorted(containers))     # New inspection is a button
        for page, function in rendered.items():
            self.assertIn(f'function {function}()', (FRONTEND / 'pages' / f'{page}_page.js').read_text(encoding='utf-8'))

    def test_every_element_a_script_looks_up_exists(self):
        """$('id') of an element that is not in index.html is null, and the page stops at that line."""
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        ids = set(re.findall(r'\bid="([\w-]+)"', html))
        for path in sorted(FRONTEND.rglob('*.js')):
            text = path.read_text(encoding='utf-8')
            made = set(re.findall(r'\bid="([\w-]+)"', text))
            self.assertEqual(set(re.findall(r"\$\('([\w-]+)'\)", text)) - ids - made, set(), path.name)

    def test_every_action_a_button_names_exists(self):
        """data-act="name:argument" runs ACTIONS.name (shell/state.js); one that is missing does nothing when clicked."""
        sources = [p.read_text(encoding='utf-8') for p in sorted(FRONTEND.rglob('*.js'))]
        text = (FRONTEND / 'index.html').read_text(encoding='utf-8') + ''.join(re.sub(r'(?m)^\s*//.*$', '', t) for t in sources)
        named = set(re.findall(r'data-act="(\w+)', text)) | set(re.findall(r"(?:segHtml|choicesHtml)\('(\w+)'", text))
        defined = set(re.findall(r'ACTIONS\.(\w+) = ', text))
        self.assertTrue(named)
        self.assertEqual(named - defined, set())


class RobotPageWiring(unittest.TestCase):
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


class PerformancePage(unittest.TestCase):
    def test_the_profile_event_is_wired_and_every_part_has_a_name(self):
        self.assertIn("on('profile'", (FRONTEND / 'app.js').read_text(encoding='utf-8'))
        tables = (FRONTEND / 'pages' / 'perf_tables.js').read_text(encoding='utf-8')
        for key in pl.STACK_KEYS:
            self.assertIn(f"'{key}'" if '.' in key else f'{key}:', tables)

    def test_the_chart_is_sized_by_its_wrapper(self):
        """A canvas sized by its own backing store grows on every redraw on a scaled display (2026-12-16)."""
        css = (FRONTEND / 'style.css').read_text(encoding='utf-8')
        self.assertRegex(css, r'#perf-chart\s*\{[^}]*position:\s*absolute[^}]*width:\s*100%[^}]*height:\s*100%')


class Commit51Fixes(unittest.TestCase):
    """Contracts between the frontend and names defined in Python: a mount literal, the fields of a frame payload, the config
    keys /api/config carries. A rename on the Python side must break a test here, because the browser reports nothing.
    """

    def source(self, *parts):
        return (FRONTEND.joinpath(*parts)).read_text(encoding='utf-8')

    def code(self, *parts):
        """The file without its // comments: a name may be DISCUSSED in a comment (each of these fixes
        records the value it replaced) without being used."""
        return re.sub(r'(?m)^\s*//.*$|(?<![:\w])//.*$', '', self.source(*parts))

    def test_the_beam_mount_is_the_name_the_schema_defines(self):
        """The mount is 'beam_underside'. With any other name rgb_top, the only beam-mounted instrument, is drawn at the side
        cameras' image-plane depth."""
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
        for parts in (('render', 'stage3d.js'), ('render', 'feeds.js'), ('render', 'pointcloud_view.js')):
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

    def test_the_map_invents_no_measured_geometry(self):
        """The usable rail span and the cart width are measured values /api/config carries; the map used
        to fall back to [-1.3, 1.3] and 0.914, which draw a plausible-looking map from a guess."""
        page = self.code('render', 'room_map.js')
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
        """[USER 2026-12-20]: the keys follow the order of the links."""
        html = (FRONTEND / 'index.html').read_text(encoding='utf-8')
        tabs = re.findall(r'<a href="#(\w+)" data-page="\w+"', html)
        app = (FRONTEND / 'app.js').read_text(encoding='utf-8')
        keys = re.findall(r"e\.key === '(\d)'\) location\.hash = '#(\w+)'", app)
        self.assertEqual([page for _, page in keys], tabs, 'the shortcuts are not the tab order')
        self.assertEqual([k for k, _ in keys], [str(i + 1) for i in range(len(tabs))])


class ModuleBoundaries(unittest.TestCase):
    """Which frontend file may use a name another one defines.

    These are classic scripts in one global scope, so a page can call a function another page defines, and it works until the
    two are loaded in the other order or one of them is not loaded. Shared names belong in logic/, render/ or shell/.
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

        Comments and strings are removed, and so is anything `path` binds itself at any depth: a local `const`, a function
        parameter or a destructured field that shares a name with a shell-level helper is not a dependency on it
        (logic/thermal.js has a local `partLabel`, logic/fusion_logic.js has parameters named health and simState).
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
        pages = {p.name for p in (FRONTEND / 'pages').glob('*_page.js')}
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

    # Not a target to split towards. A file is too long when two unrelated changes have to be made in the same place.
    # logic/fusion_logic.js (the layer state machine) and logic/projection.js (the camera model that must match
    # portal_core/calibration/pinhole.py function for function) are each one subject and stay whole ([USER 2026-12-19],
    # on sim/liveview/session.py: do not force a split to hit a line count).
    LINE_CAP = 500

    def test_no_file_grows_back_into_a_catch_all(self):
        too_long = {p.relative_to(FRONTEND).as_posix(): len(p.read_text(encoding='utf-8').splitlines())
                    for p in sorted(FRONTEND.rglob('*.js'))
                    if len(p.read_text(encoding='utf-8').splitlines()) > self.LINE_CAP}
        self.assertEqual(too_long, {})

    def test_files_that_were_split_stay_split(self):
        """Each of these was carved out of a file that did several unrelated jobs; a later change that
        folds one back in should fail here rather than quietly rebuild the catch-all."""
        for path in ('render/primitives.js', 'render/gl_cloud.js', 'render/stage_overlays.js',
                     'render/stage_input.js', 'render/stack_chart.js', 'logic/display_config.js',
                     'logic/thermal.js', 'logic/layers.js', 'pages/perf_tables.js',
                     'render/feeds.js', 'render/charts.js', 'render/room_map.js', 'shell/controls.js', 'shell/launch.js'):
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
