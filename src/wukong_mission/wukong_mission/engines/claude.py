# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Claude, through Anthropic's Messages API with structured output.

Key: ANTHROPIC_API_KEY (or ANTHROPIC_AUTH_TOKEN), in the environment or .env.
"""

import base64
import sys
from typing import Any, Optional, Sequence, Type, TypeVar

from ..llm import api_key, Image, LlmError, Part, Text

T = TypeVar('T')

# Server-side fallback: if a safety classifier declines, the API retries the
# request on Anthropic's recommended fallback model instead of returning a refusal.
# 服务端回退：安全分类器拒绝时，API 自动换推荐的备用模型重试。
FALLBACK_BETA = 'server-side-fallback-2026-07-01'


class ClaudeEngine:

    name = 'claude'
    DEFAULT_MODEL = 'claude-opus-5-5'
    KEYS = ('ANTHROPIC_API_KEY', 'ANTHROPIC_AUTH_TOKEN')

    def __init__(self, model: str = DEFAULT_MODEL, client: Optional[Any] = None,
                 timeout: float = 60.0, max_retries: int = 2) -> None:
        self.model = model
        if client is None:
            import anthropic   # imported here so offline runs do not need the package
            api_key(self.KEYS, 'Claude')
            client = anthropic.Anthropic(timeout=timeout, max_retries=max_retries)
        self.client = client

    @staticmethod
    def _block(p: Part) -> dict:
        if isinstance(p, Image):
            return {'type': 'image', 'source': {
                'type': 'base64', 'media_type': 'image/jpeg',
                'data': base64.standard_b64encode(p.jpeg).decode('ascii')}}
        if isinstance(p, Text):
            return {'type': 'text', 'text': p.text}
        raise TypeError(f'not a part of a question: {p!r}')

    def ask(self, system: str, parts: Sequence[Part], schema: Type[T],
            effort: str = 'medium', max_tokens: int = 16000) -> T:
        import anthropic
        try:
            response = self.client.beta.messages.parse(
                model=self.model,
                max_tokens=max_tokens,
                system=system,
                messages=[{'role': 'user', 'content': [self._block(p) for p in parts]}],
                output_format=schema,
                output_config={'effort': effort},
                betas=[FALLBACK_BETA],
                fallbacks='default',
            )
        except anthropic.AuthenticationError as e:
            raise LlmError(f'Claude API rejected the key: {e.message}') from e
        except anthropic.RateLimitError as e:
            raise LlmError(f'Claude API rate limit: {e.message}') from e
        except anthropic.APIStatusError as e:
            raise LlmError(f'Claude API error {e.status_code}: {e.message}') from e
        except anthropic.APIConnectionError as e:
            raise LlmError(f'cannot reach the Claude API: {e}') from e
        except anthropic.APIError as e:
            raise LlmError(f'Claude API: {e}') from e

        if response.stop_reason == 'refusal':
            details = getattr(response, 'stop_details', None)
            raise LlmError(f'model declined the request ({getattr(details, "category", None)})')
        if response.stop_reason == 'max_tokens':
            raise LlmError('model answer was cut off (max_tokens)')
        parsed = getattr(response, 'parsed_output', None)
        if parsed is None:
            raise LlmError(f'model gave no structured answer (stop_reason {response.stop_reason})')
        served = getattr(response, 'model', None)
        if isinstance(served, str) and served != self.model:
            # Another model's judgement may differ: in close_neighbours one flight's
            # house photos were judged otherwise than in 50 asks after (2026-12-07).
            print(f'[llm] answered by {served}, not {self.model} (server-side fallback)',
                  file=sys.stderr, flush=True)
        return parsed
