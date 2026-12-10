# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The contract every AI engine keeps, checked offline with a fake of its provider's client.

Each engine in llm.ENGINES has a fake here (FAKES) and passes the same tests: the
question goes out whole (system prompt, text and pictures in order, the answer's
schema, the effort), the answer comes back as the schema, and every failure is
an LlmError. A new engine needs a fake in FAKES; the test that every engine has
one fails until it does. Whether its answers are right is for its live cases
(sim/engine_check.py).
"""

import io
import os
import re
import sys
from types import SimpleNamespace
from typing import List, Literal, Optional

from PIL import Image
from pydantic import BaseModel
import pytest

from wukong_mission import llm
from wukong_mission.engines.claude import ClaudeEngine
from wukong_mission.engines.gemini import GeminiEngine, inline_refs, LEVELS

PACKAGE = os.path.join(os.path.dirname(__file__), '..', 'wukong_mission')


class Item(BaseModel):
    where: str
    size: Optional[float] = None


class Answer(BaseModel):
    kind: Literal['detached', 'townhouse_row']
    items: List[Item]
    note: str


ANSWER = Answer(kind='townhouse_row', items=[Item(where='left', size=1.5)], note='two homes')


def jpeg() -> llm.Image:
    buf = io.BytesIO()
    Image.new('RGB', (64, 48), (90, 120, 40)).save(buf, format='JPEG')
    return llm.Image(buf.getvalue())


PICTURE = jpeg()
QUESTION = [llm.Text('Photo 1 of 1.'), PICTURE, llm.Text('What kind of house?')]


def _http_error(status: int):
    import httpx2
    return httpx2.Response(status, request=httpx2.Request('POST', 'https://api.example'))


class ClaudeFake:
    """client.beta.messages.parse of Anthropic's SDK."""

    engine = ClaudeEngine
    levels = {e: e for e in llm.EFFORTS}       # how hard the engine is asked to think
    sdk = ('anthropic',)

    def __init__(self) -> None:
        self.requests: List[dict] = []
        self.reply = None
        self.beta = SimpleNamespace(messages=SimpleNamespace(parse=self._parse))

    def _parse(self, **kw):
        self.requests.append(kw)
        if isinstance(self.reply, BaseException):
            raise self.reply
        return self.reply

    def _done(self, stop_reason='end_turn', parsed=None, model=ClaudeEngine.DEFAULT_MODEL):
        self.reply = SimpleNamespace(stop_reason=stop_reason, stop_details=None,
                                     parsed_output=parsed, model=model)

    def answer(self, a: BaseModel) -> None:
        self._done(parsed=a)

    def give(self, how: str) -> None:
        import anthropic
        import httpx2
        if how == 'refused':
            self._done('refusal')
        elif how == 'cut off':
            self._done('max_tokens')
        elif how == 'malformed':
            self._done('end_turn', None)
        elif how in ('bad key', 'key not valid'):
            self.reply = anthropic.AuthenticationError('invalid x-api-key',
                                                       response=_http_error(401), body=None)
        elif how == 'rate limit':
            self.reply = anthropic.RateLimitError('slow down', response=_http_error(429),
                                                  body=None)
        elif how == 'server':
            self.reply = anthropic.InternalServerError('overloaded', response=_http_error(529),
                                                       body=None)
        elif how == 'offline':
            self.reply = anthropic.APIConnectionError(
                request=httpx2.Request('POST', 'https://api.example'))

    def sent(self) -> dict:
        r = self.requests[-1]
        (message,) = r['messages']
        import base64
        return {
            'model': r['model'], 'system': r['system'], 'effort': r['output_config']['effort'],
            'max_tokens': r['max_tokens'], 'schema': r['output_format'],
            'parts': [llm.Text(b['text']) if b['type'] == 'text'
                      else llm.Image(base64.b64decode(b['source']['data']))
                      for b in message['content']],
        }


class GeminiFake:
    """client.models.generate_content of Google's Gen AI SDK."""

    engine = GeminiEngine
    levels = LEVELS
    sdk = ('google', 'google.genai')

    def __init__(self) -> None:
        self.requests: List[dict] = []
        self.reply = None
        self.models = SimpleNamespace(generate_content=self._generate)

    def _generate(self, model, contents, config):
        self.requests.append({'model': model, 'contents': contents, 'config': config})
        if isinstance(self.reply, BaseException):
            raise self.reply
        return self.reply

    def _done(self, reason='STOP', text='', blocked=None):
        from google.genai import types
        self.reply = SimpleNamespace(
            prompt_feedback=SimpleNamespace(block_reason=blocked) if blocked else None,
            candidates=[] if blocked else [
                SimpleNamespace(finish_reason=getattr(types.FinishReason, reason))],
            text=text)

    def answer(self, a: BaseModel) -> None:
        self._done(text=a.model_dump_json())

    def give(self, how: str) -> None:
        from google.genai import errors
        import httpx2

        def api(code, status):
            return {'error': {'code': code, 'message': f'{status.lower()} here',
                              'status': status}}
        if how == 'refused':
            self._done('SAFETY')
        elif how == 'cut off':
            self._done('MAX_TOKENS', text='{"kind": "deta')
        elif how == 'malformed':
            self._done(text='{"kind": "castle", "items": [], "note": ""}')
        elif how == 'bad key':
            self.reply = errors.ClientError(401, api(401, 'UNAUTHENTICATED'))
        elif how == 'key not valid':      # what the API says to a key that is not one
            self.reply = errors.ClientError(400, {'error': {
                'code': 400, 'message': 'API key not valid. Please pass a valid API key.',
                'status': 'INVALID_ARGUMENT'}})
        elif how == 'rate limit':
            self.reply = errors.ClientError(429, api(429, 'RESOURCE_EXHAUSTED'))
        elif how == 'server':
            self.reply = errors.ServerError(503, api(503, 'UNAVAILABLE'))
        elif how == 'offline':
            self.reply = httpx2.ConnectError('connection refused')

    def sent(self) -> dict:
        r = self.requests[-1]
        (content,) = r['contents']
        c = r['config']
        return {
            'model': r['model'], 'system': c.system_instruction,
            'effort': c.thinking_config.thinking_level.name,
            'max_tokens': c.max_output_tokens, 'schema': c.response_json_schema,
            'parts': [llm.Text(p.text) if p.text is not None else llm.Image(p.inline_data.data)
                      for p in content.parts],
        }


FAKES = {'claude': ClaudeFake, 'gemini': GeminiFake}


@pytest.fixture(params=sorted(FAKES))
def fake(request):
    return FAKES[request.param]()


def test_every_engine_has_a_fake_here():
    assert sorted(FAKES) == sorted(llm.ENGINES)


def test_every_effort_goes_out_as_the_engine_s_own(fake):
    assert set(fake.levels) == set(llm.EFFORTS)
    for effort in llm.EFFORTS:      # through the SDK's own types, which check the level
        fake.answer(ANSWER)
        fake.engine(client=fake).ask('s', QUESTION, Answer, effort=effort)
        assert fake.sent()['effort'] == fake.levels[effort]


def test_an_answer_comes_back_as_the_schema(fake):
    fake.answer(ANSWER)
    got = fake.engine(client=fake).ask('You look at houses.', QUESTION, Answer)
    assert isinstance(got, Answer) and got == ANSWER


def test_the_question_goes_out_whole(fake):
    fake.answer(ANSWER)
    fake.engine(model='some-model', client=fake).ask('You look at houses.', QUESTION, Answer,
                                                     effort='high', max_tokens=4000)
    s = fake.sent()
    assert (s['model'], s['system'], s['effort'], s['max_tokens']) == (
        'some-model', 'You look at houses.', fake.levels['high'], 4000)
    assert s['parts'] == QUESTION      # in order, the picture's bytes as they were


def test_the_answer_s_schema_is_asked_for(fake):
    fake.answer(ANSWER)
    fake.engine(client=fake).ask('s', QUESTION, Answer)
    schema = fake.sent()['schema']
    if isinstance(schema, dict):       # as JSON: every part written out, no references
        assert '$ref' not in str(schema) and '$defs' not in schema
        assert schema['properties']['kind']['enum'] == ['detached', 'townhouse_row']
        assert 'where' in schema['properties']['items']['items']['properties']
    else:
        assert schema is Answer


@pytest.mark.parametrize('how, says', [
    ('refused', 'declined'),
    ('cut off', 'cut off'),
    ('malformed', 'no structured answer'),
    ('bad key', 'rejected the key'),
    ('key not valid', 'rejected the key'),
    ('rate limit', 'rate limit'),
    ('server', 'error 5'),
    ('offline', 'cannot reach'),
])
def test_every_failure_is_an_llm_error(fake, how, says):
    fake.give(how)
    with pytest.raises(llm.LlmError, match=says):
        fake.engine(client=fake).ask('s', QUESTION, Answer)


@pytest.mark.parametrize('name', sorted(llm.ENGINES))
def test_without_a_key_it_says_which_one_to_set(monkeypatch, name):
    monkeypatch.delenv('WUKONG_ROOT', raising=False)      # no .env either
    cls = FAKES[name].engine
    for k in cls.KEYS:
        monkeypatch.delenv(k, raising=False)
    with pytest.raises(llm.LlmError, match=cls.KEYS[0]):
        llm.make_engine(name)


@pytest.mark.parametrize('name', sorted(llm.ENGINES))
def test_without_its_sdk_it_says_how_to_install_it(monkeypatch, name):
    fake = FAKES[name]
    for module in fake.sdk:
        monkeypatch.setitem(sys.modules, module, None)    # import fails, as when missing
    monkeypatch.setenv(fake.engine.KEYS[0], 'test-key')
    with pytest.raises(llm.LlmError, match='05_python_deps.sh'):
        llm.make_engine(name)


def test_the_engine_is_chosen_by_name_model_or_wukong_engine(monkeypatch):
    monkeypatch.delenv('WUKONG_ROOT', raising=False)
    monkeypatch.delenv(llm.ENGINE_VARIABLE, raising=False)
    assert llm.engine_choice() == (llm.DEFAULT_ENGINE, None)
    assert llm.engine_choice('Gemini:gemini-x-pro') == ('gemini', 'gemini-x-pro')
    monkeypatch.setenv(llm.ENGINE_VARIABLE, 'gemini')
    assert llm.engine_choice() == ('gemini', None)
    e = llm.make_engine(client=GeminiFake())
    assert (e.name, e.model) == ('gemini', GeminiEngine.DEFAULT_MODEL)
    e = llm.make_engine('claude', 'claude-other', client=ClaudeFake())
    assert llm.describe(e) == 'claude:claude-other'
    with pytest.raises(llm.LlmError, match='unknown AI engine "gpt"'):
        llm.engine_choice('gpt')


def test_only_the_engines_import_a_provider_s_sdk():
    sdk = re.compile(r'^\s*(import|from)\s+(anthropic|openai|google\.genai|google\s+import\s+'
                     r'genai)\b', re.M)
    found = []
    for root, _, files in os.walk(PACKAGE):
        if os.path.basename(root) == 'engines':
            continue
        for f in files:
            if f.endswith('.py'):
                with open(os.path.join(root, f), encoding='utf-8') as src:
                    if sdk.search(src.read()):
                        found.append(f)
    assert not found, f'import a provider SDK outside engines/: {found}'


def test_claude_says_when_another_model_answered(capsys):
    fake = ClaudeFake()
    fake._done(parsed=ANSWER, model='claude-other')
    assert ClaudeEngine(client=fake).ask('s', QUESTION, Answer) == ANSWER
    assert f'answered by claude-other, not {ClaudeEngine.DEFAULT_MODEL}' in \
        capsys.readouterr().err
    fake.answer(ANSWER)
    ClaudeEngine(client=fake).ask('s', QUESTION, Answer)
    assert capsys.readouterr().err == ''


def test_gemini_asks_v1beta_where_preview_models_are_served(monkeypatch):
    from google import genai
    made = {}
    monkeypatch.setattr(genai, 'Client', lambda **kw: made.update(kw) or 'client')
    monkeypatch.setenv('GEMINI_API_KEY', 'test-key')
    e = GeminiEngine(model='gemini-robotics-er-2-preview', timeout=20.0, max_retries=1)
    o = made['http_options']
    assert e.client == 'client' and made['api_key'] == 'test-key'
    assert (o.api_version, o.timeout, o.retry_options.attempts) == ('v1beta', 20000, 2)


def test_gemini_says_a_question_blocked_before_any_answer_was_declined():
    fake = GeminiFake()
    fake._done(blocked=SimpleNamespace(name='PROHIBITED_CONTENT'))
    with pytest.raises(llm.LlmError, match='declined the request .PROHIBITED_CONTENT'):
        GeminiEngine(client=fake).ask('s', QUESTION, Answer)


def test_a_schema_s_references_are_written_out():
    schema = inline_refs(Answer.model_json_schema())
    assert '$defs' not in schema
    assert schema['properties']['items']['items']['properties']['where']['type'] == 'string'


def test_a_picture_is_sent_as_a_jpeg_no_larger_than_max_side(tmp_path):
    p = tmp_path / 'big.png'
    Image.new('RGB', (3000, 1000), (200, 10, 10)).save(p)
    with Image.open(io.BytesIO(llm.image(str(p)).jpeg)) as img:
        assert img.format == 'JPEG' and max(img.size) == llm.MAX_SIDE
