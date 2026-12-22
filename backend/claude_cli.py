"""A model for the agent's seat: one `claude -p` call per question, on the login this machine already has.

The call gets no tools, no MCP servers, no settings and an empty working directory, so the model sees the system prompt
and the view and nothing of this repository. The text of the view leaves the machine. No key is read or stored here.
"""
from __future__ import annotations

import json
import subprocess
import tempfile

from decision.agent import ANSWER_KEYS

_TEXT, _LIST = {'type': 'string'}, {'type': 'array', 'items': {'type': 'string'}}
_LISTS = ('waypoints', 'targets', 'open_points')
# Wrapped in one key: the service refuses a schema whose top level is a choice.
_ANSWERS = {'anyOf': [
    {'type': 'object', 'additionalProperties': False, 'required': list(keys),
     'properties': {k: {'const': action} if k == 'action' else _LIST if k in _LISTS else _TEXT for k in keys}}
    for action, keys in ANSWER_KEYS.items()]}
ANSWER_SCHEMA = {'type': 'object', 'additionalProperties': False, 'required': ['answer'], 'properties': {'answer': _ANSWERS}}


class ClaudeCli:
    def __init__(self, model: str | None, *, timeout_s: float, run=subprocess.run):
        """model: a name `claude --model` takes, None for the command's default. used: the models that really answered, as the command reports them."""
        self.model, self.timeout_s, self._run, self.used = model, timeout_s, run, set()

    def __call__(self, system: str, prompt: str) -> str:
        with tempfile.TemporaryDirectory(prefix='agent_seat_') as empty:
            done = self._run(['claude', '-p', *(['--model', self.model] if self.model else []), '--system-prompt', system, '--tools', '',
                              '--strict-mcp-config', '--setting-sources', '', '--no-session-persistence',
                              '--output-format', 'json', '--json-schema', json.dumps(ANSWER_SCHEMA)],
                             input=prompt, capture_output=True, text=True, encoding='utf-8', cwd=empty,
                             timeout=self.timeout_s)
        try:
            reply = json.loads(done.stdout)
        except ValueError:
            raise RuntimeError(f'claude exited {done.returncode}: {(done.stderr or done.stdout)[-300:]}') from None
        if done.returncode or reply.get('is_error'):
            raise RuntimeError(f"claude exited {done.returncode}: {str(reply.get('result'))[:300]}")
        self.used |= set(reply.get('modelUsage') or {})
        answer = (reply.get('structured_output') or {}).get('answer')
        return str(reply.get('result') or '') if answer is None else json.dumps(answer, ensure_ascii=False)
