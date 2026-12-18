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
        js = (ROOT / 'frontend' / 'pages' / 'perf_page.js').read_text(encoding='utf-8')            # the page that shows it
        css = (ROOT / 'frontend' / 'style.css').read_text(encoding='utf-8')
        # both charts must be sized by their wrapper: a canvas sized by its device-pixel backing store grows on every
        # redraw on a scaled display (user report 2026-12-16, history chart covering the tables)
        self.assertRegex(css, r'#perf-chart,\s*#hist-chart\s*\{[^}]*position:\s*absolute[^}]*width:\s*100%[^}]*height:\s*100%')
        for key in pl.STACK_KEYS:                      # every part has a display label
            self.assertIn(f"'{key}'" if '.' in key else f'{key}:', js)
