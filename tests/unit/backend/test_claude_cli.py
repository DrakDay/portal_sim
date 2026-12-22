"""backend/claude_cli.py: what is asked of the command and how its reply is read. The command itself is never run."""
from __future__ import annotations

import json
import unittest
from pathlib import Path
from types import SimpleNamespace

from backend.claude_cli import ClaudeCli


def client(stdout, returncode=0, calls=None):
    def run(args, **kw):
        if calls is not None:
            calls.append((args, kw, list(Path(kw['cwd']).iterdir())))
        return SimpleNamespace(stdout=stdout, stderr='boom', returncode=returncode)
    return ClaudeCli('some-model', timeout_s=9.0, run=run)


class Cli(unittest.TestCase):
    def test_the_model_gets_the_view_and_no_way_to_look_around(self):
        calls = []
        cli = client(json.dumps(dict(structured_output=dict(answer=dict(action='conclude')), modelUsage={'m-1': {}})), calls=calls)
        self.assertEqual(json.loads(cli('rules', '{"view": 1}')), dict(action='conclude'))
        (args, kw, files), = calls
        self.assertEqual(args[args.index('--tools') + 1], '')
        self.assertEqual(args[args.index('--setting-sources') + 1], '')
        self.assertIn('--strict-mcp-config', args)
        self.assertEqual((kw['input'], kw['timeout'], files), ('{"view": 1}', 9.0, []))
        self.assertEqual(cli.used, {'m-1'})

    def test_without_a_model_name_the_command_picks_its_own(self):
        calls = []
        cli = client(json.dumps(dict(result='{}')), calls=calls)
        cli.model = None
        cli('rules', '{}')
        self.assertNotIn('--model', calls[0][0])

    def test_a_failed_call_raises_with_its_reason(self):
        with self.assertRaisesRegex(RuntimeError, 'usage limit'):
            client(json.dumps(dict(is_error=True, result='usage limit')))('s', 'p')
        with self.assertRaisesRegex(RuntimeError, 'boom'):
            client('', returncode=1)('s', 'p')


if __name__ == '__main__':
    unittest.main()
