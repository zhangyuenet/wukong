# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The AI engines, one module each: the only modules that import a provider's SDK.

Each holds one class with name, DEFAULT_MODEL, __init__(model, client=None,
timeout=60.0, max_retries=2) and ask() as llm.Engine describes. A new one is listed
in llm.ENGINES and given a fake client in test/test_engines.py, which runs the
same contract on every engine.
"""
