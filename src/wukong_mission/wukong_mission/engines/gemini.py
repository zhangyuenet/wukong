# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Gemini, through Google's Gen AI SDK (google-genai) with a JSON schema for the answer.

Key: GEMINI_API_KEY (or GOOGLE_API_KEY), in the environment or .env. Not
GOOGLE_MAPS_API_KEY: that one is for maps.
"""

import copy
from typing import Any, Optional, Sequence, Type, TypeVar

from ..llm import api_key, Image, LlmError, Part, Text

T = TypeVar('T')

# How hard the model may think, by effort.
LEVELS = {'low': 'LOW', 'medium': 'MEDIUM', 'high': 'HIGH'}
# Where an answer ended normally.
DONE = ('STOP', 'FINISH_REASON_UNSPECIFIED')
API_VERSION = 'v1beta'


def inline_refs(schema: dict) -> dict:
    """Return a pydantic JSON schema with its $defs written out where they are used."""
    defs = schema.get('$defs', {})

    def walk(node: Any) -> Any:
        if isinstance(node, dict):
            ref = node.get('$ref')
            if isinstance(ref, str) and ref.startswith('#/$defs/'):
                return walk(copy.deepcopy(defs[ref[len('#/$defs/'):]]))
            return {k: walk(v) for k, v in node.items() if k != '$defs'}
        if isinstance(node, list):
            return [walk(v) for v in node]
        return node

    return walk(schema)


def _offline(e: BaseException) -> bool:
    """Return whether e is the HTTP transport failing (no connection, timed out)."""
    root = type(e).__module__.split('.')[0]
    return isinstance(e, (OSError, TimeoutError)) or root in ('httpx', 'httpx2', 'aiohttp',
                                                              'requests', 'urllib3')


def _name(value: Any) -> str:
    """Return an enum's name, or the value as text."""
    return getattr(value, 'name', None) or str(value)


class GeminiEngine:

    name = 'gemini'
    DEFAULT_MODEL = 'gemini-3.8-flash'
    KEYS = ('GEMINI_API_KEY', 'GOOGLE_API_KEY')

    def __init__(self, model: str = DEFAULT_MODEL, client: Optional[Any] = None,
                 timeout: float = 60.0, max_retries: int = 2) -> None:
        self.model = model
        if client is None:
            from google import genai   # imported here so offline runs do not need it
            from google.genai import types
            client = genai.Client(
                api_key=api_key(self.KEYS, 'Gemini'),
                http_options=types.HttpOptions(
                    # Preview models (gemini-robotics-er-2-preview) are served only on
                    # v1beta, which serves the others too; the SDK's default is v1.
                    api_version=API_VERSION,
                    timeout=int(timeout * 1000),
                    retry_options=types.HttpRetryOptions(attempts=max_retries + 1)))
        self.client = client

    def ask(self, system: str, parts: Sequence[Part], schema: Type[T],
            effort: str = 'medium', max_tokens: int = 16000) -> T:
        from google.genai import errors, types
        import pydantic
        content = []
        for p in parts:
            if isinstance(p, Image):
                content.append(types.Part.from_bytes(data=p.jpeg, mime_type='image/jpeg'))
            elif isinstance(p, Text):
                content.append(types.Part.from_text(text=p.text))
            else:
                raise TypeError(f'not a part of a question: {p!r}')
        config = types.GenerateContentConfig(
            system_instruction=system,
            response_mime_type='application/json',
            response_json_schema=inline_refs(schema.model_json_schema()),
            max_output_tokens=max_tokens,
            thinking_config=types.ThinkingConfig(thinking_level=LEVELS.get(effort, 'MEDIUM')))
        try:
            response = self.client.models.generate_content(
                model=self.model, contents=[types.Content(role='user', parts=content)],
                config=config)
        except errors.APIError as e:
            code = getattr(e, 'code', None)
            # A key that is not valid comes back as 400 (INVALID_ARGUMENT), not 401.
            if code in (401, 403) or (code == 400 and 'api key' in str(e.message).lower()):
                raise LlmError(f'Gemini API rejected the key: {e.message}') from e
            if code == 429:
                raise LlmError(f'Gemini API rate limit: {e.message}') from e
            raise LlmError(f'Gemini API error {code}: {e.message}') from e
        except Exception as e:  # noqa: B902 - the transport's own errors, whichever library
            if _offline(e):
                raise LlmError(f'cannot reach the Gemini API: {e}') from e
            raise

        feedback = getattr(response, 'prompt_feedback', None)
        blocked = getattr(feedback, 'block_reason', None)
        if blocked:
            raise LlmError(f'model declined the request ({_name(blocked)})')
        candidates = getattr(response, 'candidates', None) or []
        if not candidates:
            raise LlmError('model gave no answer')
        reason = _name(getattr(candidates[0], 'finish_reason', None) or 'STOP')
        if reason == 'MAX_TOKENS':
            raise LlmError('model answer was cut off (max_tokens)')
        if reason not in DONE:
            raise LlmError(f'model declined the request ({reason})')
        try:
            return schema.model_validate_json(response.text or '')
        except (pydantic.ValidationError, ValueError) as e:
            raise LlmError(f'model gave no structured answer ({str(e).splitlines()[0]})') from e
