#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Check the structure of the knowledge base (docs/KNOWLEDGE.md).

    python3 scripts/check_knowledge.py            # run by scripts/check.sh

For every skill in knowledge/skills/:
- SKILL.md's header follows the Agent Skills format and our metadata (name the
  same as the directory, a description, evidence, status, version);
- the wukong implementation it names exists, and its source names the skill back,
  so wukong's code and the skill cannot part without notice (unless retired);
- the episodes it cites exist and cite it back;
- CHANGELOG.md has an entry for its version;
- every case in assets/cases.json has its data (unless private) and the fields
  split and added_in;
- .claude/skills/<name> links to it, so a coding agent working on wukong loads it
  (unless retired).
Every episode's id is its file name, its kind is known, its skills exist, and its
topic is one of knowledge/topics.yaml. A topic with TOPIC_SKILL_AT or more episodes
has a skill, or says in topics.yaml why it has none yet (no_skill_yet).
Exit status 1 if anything is wrong.
"""

import json
import os
import re
import sys
from typing import Dict, List, Tuple

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KNOWLEDGE = os.path.join(ROOT, 'knowledge')
EVIDENCE = ('E0', 'E1', 'E2', 'E3')
STATUS = ('draft', 'candidate', 'published', 'deprecated', 'retired')
KINDS = ('fix', 'validation', 'dead-end')
SPLITS = ('dev', 'heldout')
NAME = re.compile(r'^[a-z0-9]+(-[a-z0-9]+)*$')
MAX_LINES = 500
# Episodes on one topic by which a skill is drafted (docs/KNOWLEDGE.md, section 2).
TOPIC_SKILL_AT = 3


def front_matter(path: str) -> Tuple[Dict, str]:
    """Return (YAML header, body) of a Markdown file with a --- header."""
    text = open(path, encoding='utf-8').read()
    m = re.match(r'^---\n(.*?)\n---\n(.*)$', text, re.S)
    if not m:
        return {}, text
    return yaml.safe_load(m.group(1)) or {}, m.group(2)


def check_episodes(errors: List[str]) -> Dict[str, Dict]:
    """Check every episode; return {id: header}."""
    out = {}
    folder = os.path.join(KNOWLEDGE, 'episodes')
    for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
        if not f.endswith('.md'):
            continue
        head, _ = front_matter(os.path.join(folder, f))
        where = f'knowledge/episodes/{f}'
        if head.get('id') != f[:-3]:
            errors.append(f'{where}: id {head.get("id")!r} is not the file name')
        if head.get('kind') not in KINDS:
            errors.append(f'{where}: kind {head.get("kind")!r} not one of {KINDS}')
        for s in head.get('skills') or []:
            if not os.path.isfile(os.path.join(KNOWLEDGE, 'skills', s, 'SKILL.md')):
                errors.append(f'{where}: skill {s} does not exist')
        out[f[:-3]] = head
    return out


def check_topics(episodes: Dict[str, Dict], errors: List[str]) -> Dict[str, int]:
    """Check each episode's topic against topics.yaml; return episodes per topic."""
    path = os.path.join(KNOWLEDGE, 'topics.yaml')
    topics = (yaml.safe_load(open(path, encoding='utf-8')) or {}) if os.path.isfile(path) else {}
    count = {t: 0 for t in topics}
    for e, head in episodes.items():
        t = head.get('topic')
        if t not in topics:
            errors.append(f'knowledge/episodes/{e}.md: topic {t!r} is not in topics.yaml')
        else:
            count[t] += 1
    for t, n in count.items():
        info = topics[t] or {}
        if not NAME.match(t) or not info.get('about'):
            errors.append(f'knowledge/topics.yaml: {t} needs a lowercase-hyphen name and about')
        for s in info.get('skills') or []:
            if not os.path.isfile(os.path.join(KNOWLEDGE, 'skills', s, 'SKILL.md')):
                errors.append(f'knowledge/topics.yaml: {t}: skill {s} does not exist')
        if n >= TOPIC_SKILL_AT and not info.get('skills') and not info.get('no_skill_yet'):
            errors.append(f'knowledge/topics.yaml: {t} has {n} episodes and no skill: draft one '
                          f'(keep the runs and cut cases), or say why not yet (no_skill_yet)')
    return count


def check_skill(name: str, episodes: Dict[str, Dict], errors: List[str]) -> None:
    """Check one skill directory."""
    folder = os.path.join(KNOWLEDGE, 'skills', name)
    where = f'knowledge/skills/{name}'
    path = os.path.join(folder, 'SKILL.md')
    if not os.path.isfile(path):
        errors.append(f'{where}: no SKILL.md')
        return
    head, body = front_matter(path)
    meta = head.get('metadata') or {}
    if head.get('name') != name or not NAME.match(name) or len(name) > 64:
        errors.append(f'{where}: name {head.get("name")!r} must be the directory name, '
                      'lowercase words joined by hyphens')
    if not head.get('description') or len(head['description']) > 1024:
        errors.append(f'{where}: description missing or over 1024 characters')
    if any(not isinstance(v, str) for v in meta.values()):
        errors.append(f'{where}: metadata values must be strings (Agent Skills format)')
    if meta.get('evidence') not in EVIDENCE:
        errors.append(f'{where}: evidence {meta.get("evidence")!r} not one of {EVIDENCE}')
    status = meta.get('status')
    if status not in STATUS:
        errors.append(f'{where}: status {status!r} not one of {STATUS}')
    version = str(meta.get('version', ''))
    if not re.match(r'^\d+\.\d+$', version):
        errors.append(f'{where}: version {version!r} is not MAJOR.MINOR')
    if len(body.splitlines()) > MAX_LINES:
        errors.append(f'{where}: SKILL.md body over {MAX_LINES} lines; split the skill')
    log = os.path.join(folder, 'CHANGELOG.md')
    if not os.path.isfile(log) or f'## [{version}]' not in open(log, encoding='utf-8').read():
        errors.append(f'{where}: CHANGELOG.md has no "## [{version}]" entry')
    for e in [x.strip() for x in str(meta.get('episodes', '')).split(',') if x.strip()]:
        if e not in episodes:
            errors.append(f'{where}: episode {e} does not exist')
        elif name not in (episodes[e].get('skills') or []):
            errors.append(f'{where}: episode {e} does not list this skill')
    if status == 'retired':
        return
    # wukong uses its own skill: the implementation exists and names the skill back.
    m = re.match(r'^(\S+)\s+\((\w+)\)$', str(meta.get('implementation', '')))
    if not m:
        errors.append(f'{where}: implementation must read "<path> (<function>)"')
    else:
        src = os.path.join(ROOT, m.group(1))
        if not os.path.isfile(src):
            errors.append(f'{where}: implementation {m.group(1)} does not exist')
        else:
            text = open(src, encoding='utf-8').read()
            if not re.search(rf'^\s*def {m.group(2)}\(', text, re.M):
                errors.append(f'{where}: {m.group(2)} is not defined in {m.group(1)}')
            if f'knowledge/skills/{name}' not in text:
                errors.append(f'{where}: {m.group(1)} does not name knowledge/skills/{name} '
                              'back')
    link = os.path.join(ROOT, '.claude', 'skills', name)
    if os.path.realpath(link) != os.path.realpath(folder):
        errors.append(f'{where}: .claude/skills/{name} does not link to it')
    cases = os.path.join(folder, 'assets', 'cases.json')
    for c in json.load(open(cases)) if os.path.isfile(cases) else []:
        data = os.path.join(folder, 'assets', 'cases', c.get('derived_from', c['id']) + '.npz')
        if not c.get('private') and not c.get('inline') and not os.path.isfile(data):
            errors.append(f'{where}: case {c["id"]} has no data')
        if c.get('split') not in SPLITS or 'added_in' not in c:
            errors.append(f'{where}: case {c["id"]} needs split ({SPLITS}) and added_in')


def main() -> int:
    errors: List[str] = []
    episodes = check_episodes(errors)
    topics = check_topics(episodes, errors)
    skills = sorted(os.listdir(os.path.join(KNOWLEDGE, 'skills')))
    for name in skills:
        check_skill(name, episodes, errors)
    for e in errors:
        print(f'  {e}')
    print(f'knowledge: {len(skills)} skill(s), {len(episodes)} episode(s) in '
          f'{sum(n > 0 for n in topics.values())} topic(s), {len(errors)} problem(s)')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
