# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The AI engine: which model answers Wukong's questions, and the one call they all make.

Wukong asks a model four things: what kind of house it is looking at
(classify.py), whether a photo shows a gutter that needs attention and where one
home of a row ends (judge.py), and what the homeowner asked for (planner.py).
Each asks through an Engine: a system prompt, text and pictures, and a pydantic
schema the answer must fill. The engine is chosen by name, with run_task's
--engine or the WUKONG_ENGINE variable (environment or .env): claude, the
default, or gemini; "gemini:<model>" picks the model too. Only the modules in
wukong_mission/engines/ import a provider's SDK (test_engines checks it), so
adding a provider is one module there and one line in ENGINES.

Whichever engine answers, the rules stay: the model only proposes, every plan
passes check_plan() before takeoff, and no model call is in the flight's control
loop (docs/CONVENTIONS.md). Before switching engines for real flights, run its
cases (sim/engine_check.py, docs/DEV_SETUP.md).

API keys come from the environment or the repository's .env, never committed.
"""

from dataclasses import dataclass
import importlib
import io
import os
from typing import Any, Optional, Protocol, Sequence, Tuple, Type, TypeVar, Union

T = TypeVar('T')

# Name -> 'module:class'.
ENGINES = {
    'claude': 'wukong_mission.engines.claude:ClaudeEngine',
    'gemini': 'wukong_mission.engines.gemini:GeminiEngine',
}
DEFAULT_ENGINE = 'claude'
ENGINE_VARIABLE = 'WUKONG_ENGINE'
EFFORTS = ('low', 'medium', 'high')

MAX_SIDE = 1568   # px: pictures are sent no larger (Claude downscales larger ones anyway)


class LlmError(RuntimeError):
    """The model could not produce a usable answer (network, refusal, bad output)."""


@dataclass(frozen=True)
class Text:
    """Text in a question."""

    text: str


@dataclass(frozen=True)
class Image:
    """A picture in a question: JPEG bytes."""

    jpeg: bytes


Part = Union[Text, Image]


def image(path: str) -> Image:
    """Read a picture for a question: RGB, at most MAX_SIDE px, as JPEG."""
    from PIL import Image as PilImage
    with PilImage.open(path) as img:
        img = img.convert('RGB')
        img.thumbnail((MAX_SIDE, MAX_SIDE))
        buf = io.BytesIO()
        img.save(buf, format='JPEG', quality=88)
    return Image(buf.getvalue())


class Engine(Protocol):
    """One model behind one provider's API."""

    name: str     # as in ENGINES
    model: str

    def ask(self, system: str, parts: Sequence[Part], schema: Type[T],
            effort: str = 'medium', max_tokens: int = 16000) -> T:
        """
        Ask once; return the answer as schema (a pydantic model).

        effort: low, medium or high, how hard the model may think. Every failure
        (no key, network, rate limit, refusal, a cut-off or malformed answer)
        raises LlmError, so that callers have one failure path (planning: do not
        take off; a photo: no verdict).
        """


def load_dotenv(path: Optional[str] = None) -> None:
    """Load KEY=VALUE lines from .env into os.environ, without overriding."""
    if path is None:
        root = os.environ.get('WUKONG_ROOT')
        if not root:
            return
        path = os.path.join(root, '.env')
    if not os.path.isfile(path):
        return
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            key, value = line.split('=', 1)
            key, value = key.strip(), value.strip().strip('"').strip("'")
            if value and key not in os.environ:
                os.environ[key] = value


def api_key(names: Sequence[str], engine: str) -> str:
    """Return the first of the variables names that is set, or raise LlmError saying which."""
    load_dotenv()
    for n in names:
        if os.environ.get(n):
            return os.environ[n]
    raise LlmError(f'no {engine} API key: set {" or ".join(names)} in the environment or in '
                   f'{os.environ.get("WUKONG_ROOT", "<repo>")}/.env, or use --offline')


def engine_choice(spec: Optional[str] = None) -> Tuple[str, Optional[str]]:
    """
    Return (engine, model or None) from "name" or "name:model".

    spec None: WUKONG_ENGINE from the environment or .env, else the default.
    """
    if not spec:
        load_dotenv()
        spec = os.environ.get(ENGINE_VARIABLE) or DEFAULT_ENGINE
    name, _, model = spec.strip().partition(':')
    name = name.strip().lower()
    if name not in ENGINES:
        raise LlmError(f'unknown AI engine "{name}": one of {", ".join(ENGINES)}')
    return name, (model.strip() or None)


def make_engine(spec: Optional[str] = None, model: Optional[str] = None,
                **kwargs: Any) -> Engine:
    """
    Return the engine spec names, asking model (else the one spec names, else its default).

    kwargs go to the engine (client=, timeout=, max_retries=). Raises LlmError for an
    unknown engine, a missing SDK or a missing key.
    """
    name, named = engine_choice(spec)
    module, _, cls = ENGINES[name].partition(':')
    try:     # an engine imports its SDK when it is made
        engine_cls = getattr(importlib.import_module(module), cls)
        return engine_cls(model=model or named or engine_cls.DEFAULT_MODEL, **kwargs)
    except ImportError as e:
        raise LlmError(f'the {name} engine needs its SDK ({e.name}): '
                       f'run scripts/setup/05_python_deps.sh') from e


def describe(engine: Engine) -> str:
    """Return "name:model", as --engine takes it."""
    return f'{engine.name}:{engine.model}'
