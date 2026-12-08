# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The one structured call: which model answered."""

from types import SimpleNamespace

from wukong_mission import llm


class _Client:
    def __init__(self, served):
        self.beta = SimpleNamespace(messages=SimpleNamespace(parse=self._parse))
        self.served = served

    def _parse(self, **kw):
        return SimpleNamespace(stop_reason='end_turn', stop_details=None,
                               parsed_output='answer', model=self.served)


def test_an_answer_from_the_fallback_model_is_logged(capsys):
    assert llm.parse(_Client('claude-other'), 'claude-opus-5-5', 'system', [], str) == 'answer'
    assert 'answered by claude-other, not claude-opus-5-5' in capsys.readouterr().err


def test_an_answer_from_the_model_asked_is_not(capsys):
    assert llm.parse(_Client('claude-opus-5-5'), 'claude-opus-5-5', 'system', [], str) == 'answer'
    assert capsys.readouterr().err == ''
