"""portal_core/inspection/contracts.py: a decision from the seat is accepted only in exactly its documented shape."""
from __future__ import annotations

import unittest

from portal_core.inspection import DECISION_SCHEMA, ContractError, validate_decision


def dispatch(**request):
    req = dict(waypoints=['wp_1'], targets=['f1'], question='is it hot?', completion='photographed')
    req.update(request)
    return dict(schema=DECISION_SCHEMA, action='dispatch', rationale='hot bearing', request=req)


class Decision(unittest.TestCase):
    def test_well_formed_documents_pass(self):
        validate_decision(dispatch())
        validate_decision(dict(schema=DECISION_SCHEMA, action='conclude', rationale='nothing',
                               conclusion=dict(summary='healthy', unresolved=[])))

    def test_each_defect_is_named(self):
        cases = {
            'decision.action': dict(dispatch(), action='retry'),
            'unexpected': dict(dispatch(), confidence=0.9),
            'decision.schema': dict(dispatch(), schema='other/1'),
            'decision.rationale': dict(dispatch(), rationale='  '),
            'waypoints: expected at least one': dispatch(waypoints=[]),
            'decision.request.question': dispatch(question=''),
            'expected an object': ['dispatch'],
        }
        for needle, doc in cases.items():
            with self.subTest(needle), self.assertRaises(ContractError) as ctx:
                validate_decision(doc)
            self.assertIn(needle, str(ctx.exception))


if __name__ == '__main__':
    unittest.main()
