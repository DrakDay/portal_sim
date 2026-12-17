"""Frontend script wiring: index.html loads every script exactly once, in an order that works.

The frontend is a set of classic scripts sharing one global scope (no bundler, no modules). A function declared in a
later script cannot be called while an earlier script loads, and a `const` cannot be read before its script ran; the
Node test loads the scripts in index.html order against a stub DOM and fails on any load-time error.
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FRONTEND = ROOT / 'frontend'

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
    "['renderTop','renderTimeline','renderSide','renderStage','renderSensors','renderPerf'].filter(n => typeof globalThis[n] !== 'function')", ctx);
  out.state = vm.runInContext("typeof S === 'object' && typeof schedule === 'function'", ctx);
}
console.log(JSON.stringify(out));
"""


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


if __name__ == '__main__':
    unittest.main()
