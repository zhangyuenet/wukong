# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""An AI engine for tests: queued answers, every question recorded; no network."""

from typing import Any, List, Sequence

from wukong_mission import llm


class FakeEngine:
    """Answers each ask() with the next queued answer; raises it if it is an exception."""

    name = 'fake'
    model = 'fake-model'

    def __init__(self, *answers: Any) -> None:
        self.answers: List[Any] = list(answers)
        self.asked: List[dict] = []

    def ask(self, system: str, parts: Sequence[llm.Part], schema: type,
            effort: str = 'medium', max_tokens: int = 16000) -> Any:
        self.asked.append({'system': system, 'parts': list(parts), 'schema': schema,
                           'effort': effort, 'max_tokens': max_tokens})
        if not self.answers:
            raise llm.LlmError('model gave no structured answer (nothing queued)')
        answer = self.answers.pop(0)
        if isinstance(answer, BaseException):
            raise answer
        assert isinstance(answer, schema), f'queued a {type(answer).__name__} for {schema}'
        return answer

    def texts(self, k: int = -1) -> str:
        """Return the text parts of question k, joined."""
        return '\n'.join(p.text for p in self.asked[k]['parts'] if isinstance(p, llm.Text))

    def images(self, k: int = -1) -> List[bytes]:
        """Return the pictures of question k, as JPEG bytes."""
        return [p.jpeg for p in self.asked[k]['parts'] if isinstance(p, llm.Image)]
