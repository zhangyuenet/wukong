# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Record a flight's decisions, and make them again offline with the code as it is now.

Now and then a decision in Gazebo goes otherwise than offline (row_middle's far
low ring once found no slope down), and what the drone knew then cannot be
rebuilt from the points a run keeps. Recorder keeps every input of a HouseTask's
decisions: each decision's label and pose, how many scans had come in, the
house-type answer and the looks' (HouseTask._look), and the depth behind every
frame (DepthRecord, with which frames the voxel map took when). replay() makes a
new HouseTask, gives it the same inputs in the same order, and lists each
decision's note beside the one recorded. Stopped after a given decision, the task
can be asked anything.
Gazebo 中偶尔有决策和离线时不一样（row_middle 远侧低圈曾找不到下降的坡道），而运行后
保留的点无法还原飞机当时知道的东西。Recorder 记下 HouseTask 每次决策的全部输入：标签和
位姿、当时到了几次扫描、房屋类型的回答，以及每一帧背后的深度（DepthRecord，连同体素
地图每次取走了哪些帧）。replay() 新建一个 HouseTask，按同样的顺序给它同样的输入，逐条
列出每次决策的说明和记录的对比；停在某次决策之后，可以向任务查询任何东西。

Photos other than the overview are not given again: they are judged after the
flight, and steer nothing in it. A look's photo (HouseTask._look) is given again for
its pose, and the model's answer comes from the record, as the house type's does.
"""

import dataclasses
from dataclasses import dataclass
import json
import os
import shutil
import tempfile
from typing import Callable, Dict, List, Optional, Sequence

from wukong_perception import geometry
from wukong_perception.depth_record import DepthRecord, SCAN
import yaml

from .classify import Classification, WhatIsIt
from .explore import ExploreConfig
from .gutter_task import GutterRequest
from .house_task import (HouseTask, LOOK_AT, OVERVIEW, OVERVIEW_LEFT, OVERVIEW_RIGHT,
                         SurveyConfig, TOP_VIEW)
from .inspection import InspectionConfig
from .judge import FakeJudge
from .prior import save_heights, spec_of
from .world import load_world

DECISIONS = 'decisions.json'
DEPTH = 'depth_record.npz'
PRIOR = 'site_prior.npz'        # the site prior's heights the flight had, if any


class _RecordingClassifier:
    """Passes classify_house, what_is_it and mark_target on, and keeps each answer or failure."""

    def __init__(self, inner, events: List[dict]) -> None:
        self.inner, self.events = inner, events
        if hasattr(inner, 'what_is_it'):
            self.what_is_it = self._what_is_it
        if hasattr(inner, 'mark_target'):
            self.mark_target = self._mark_target

    def _mark_target(self, *args: object, **kwargs: object) -> dict:
        try:
            a = self.inner.mark_target(*args, **kwargs)
        except Exception as e:  # noqa: B902 - kept, then raised again as it was
            self.events.append({'mark_error': str(e), 'error_type': type(e).__name__})
            raise
        self.events.append({'mark': a})
        return a

    def _what_is_it(self, *args: object, **kwargs: object) -> WhatIsIt:
        try:
            a = self.inner.what_is_it(*args, **kwargs)
        except Exception as e:  # noqa: B902 - kept, then raised again as it was
            self.events.append({'look_error': str(e), 'error_type': type(e).__name__})
            raise
        self.events.append({'look': a.model_dump()})
        return a

    def classify_house(self, *args: object, **kwargs: object) -> Classification:
        try:
            c = self.inner.classify_house(*args, **kwargs)
        except Exception as e:  # noqa: B902 - kept, then raised again as it was
            # The message as the task words it (str(e)), and the type apart.
            # 消息按任务的写法保存（str(e)），类型另存。
            self.events.append({'house_error': str(e), 'error_type': type(e).__name__})
            raise
        self.events.append({'house': dataclasses.asdict(c)})
        return c


def decide_error(e: Exception) -> str:
    """Return the note MissionNode gives a decision that raised e."""
    return f'error: {e}'


class Recorder:
    """
    Keep the inputs of a HouseTask's decisions; save them with save().

    Made before task.attach() (or before flying offline), after the
    classifier is set: it wraps task.on_decide, task.on_photo and the
    classifier. The depth source must record (DepthCamera(record=True)).
    在 task.attach() 之前（离线时在飞行之前）、设置分类器之后创建：它包装
    task.on_decide、task.on_photo 和分类器。深度来源须开启记录。
    """

    def __init__(self, task: HouseTask, world_path: str) -> None:
        self.task = task
        self.events: List[dict] = []
        with open(world_path, encoding='utf-8') as f:
            world_yaml = f.read()
        # The site prior as the task has it, its heights saved beside the decisions
        # (save()): a replay reads the map from the record, not from where it was.
        self.prior = getattr(task, 'prior', None)
        if self.prior is not None:
            data = yaml.safe_load(world_yaml) or {}
            data['prior'] = spec_of(self.prior, PRIOR)
            world_yaml = yaml.safe_dump(data, sort_keys=False)
        self.meta = {
            'version': 1, 'world_yaml': world_yaml, 'start': list(task.start),
            'facing': task.facing, 'instruction': task.instruction,
            'request': dataclasses.asdict(task.request),
            'cfg': dataclasses.asdict(task.cfg), 'survey': dataclasses.asdict(task.survey),
            'explore': dataclasses.asdict(task.explore), 'register': task.register,
            # Without one, the task refuses to inspect at discovery. 没有分类器时，
            # 任务在发现阶段就拒绝检查。
            'classifier': getattr(task, 'classifier', None) is not None,
            # Whether it could mark the target from above: then the flight went up
            # for the photo, also where no answer came of it (the way not seen
            # free, no photo).
            'marks': hasattr(getattr(task, 'classifier', None), 'mark_target'),
            'depth_range': geometry.DEPTH_RANGE}
        decide, photo = task.on_decide, task.on_photo

        def on_decide(label: str, pose: Sequence[float]):
            depth = task.depth
            record = getattr(depth, 'record', None)
            # How often the voxel map had taken frames, before and after: offline
            # it also takes some between decisions. 体素地图在决策前后各取过几次帧：
            # 离线时决策之间也会取。
            # Whether the down camera was there for this decision: it is found
            # in flight, once its camera info comes. 这次决策时是否有下视相机：飞行中
            # 收到它的相机参数后才知道。
            # And whether the gimbal camera was, for the same reason (HouseTask._look).
            event = {'decide': label, 'pose': [float(v) for v in pose],
                     'scans': len(depth.clouds), 'rays': len(getattr(depth, 'rays', [])),
                     'takes_before': len(record.taken) if record is not None else None,
                     'down': bool(task.has_down_camera()), 'gimbal': bool(task.has_gimbal())}
            self.events.append(event)
            try:
                out = decide(label, pose)
            except Exception as e:  # noqa: B902 - noted as MissionNode notes it, raised again
                event.update(note=decide_error(e), skills=0)
                raise
            else:
                event.update(note=out[2], skills=len(out[0] or []))
            finally:
                event['takes'] = len(record.taken) if record is not None else None
            return out

        def on_photo(label: str, path: str, pose: Sequence[float]) -> None:
            self.events.append({'photo': label, 'path': os.path.basename(path),
                                'pose': [float(v) for v in pose]})
            return photo(label, path, pose)
        task.on_decide, task.on_photo = on_decide, on_photo
        if getattr(task, 'classifier', None) is not None:
            task.classifier = _RecordingClassifier(task.classifier, self.events)

    def save(self, out_dir: str) -> str:
        """Write DECISIONS and DEPTH into out_dir; return what was saved, for the log."""
        record = getattr(self.task.depth, 'record', None)
        with open(os.path.join(out_dir, DECISIONS), 'w', encoding='utf-8') as f:
            # Whether the photos were planned for the gimbal camera: the vehicle
            # said so in flight, and a replay has no vehicle to ask. 拍照计划是否按
            # 云台相机做的：飞行中由飞机告知，重放时没有飞机可问。
            gimbal = getattr(self.task, 'gimbal_used', None)
            json.dump(dict(self.meta, events=self.events, gimbal=gimbal), f)
        if self.prior is not None and self.prior.has_heights:
            p = self.prior
            save_heights(os.path.join(out_dir, PRIOR), p.origin, p.res, p.buildings, p.other)
        decided = sum(1 for e in self.events if 'decide' in e)
        if record is None:
            return f'{decided} decision(s), no depth record (the camera did not record)'
        path = os.path.join(out_dir, DEPTH)
        record.save(path)
        return (f'{decided} decision(s), {len(record.frames)} depth frame(s), '
                f'{os.path.getsize(path) / 1e6:.1f} MB')


class ReplayError(RuntimeError):
    """The task now asks for inputs the recorded flight never gave it."""


class ReplayDepth:
    """Stands in for DepthCamera: what the recorded flight's cameras had at each decision."""

    def __init__(self, record: DepthRecord) -> None:
        record.check_range()
        self.record = record
        scans = [f for f in record.frames if f.kind == SCAN]
        self._clouds = [f.points() for f in scans]
        self._labels = [f.label for f in scans]
        self._poses = [f.pose for f in scans]
        self._rays = [f.rays() for f in scans if f.free]
        self.clouds: list = []
        self.labels: List[str] = []
        self.poses: list = []
        self.rays: list = []
        self._given = 0                 # recorded takes given so far
        self._first, self._last = 0, 0  # the decision's recorded takes: [first, last)
        self.calls = 0                  # take_frames() calls in this decision

    def begin(self, scans: int, rays: int, first: int, last: int) -> None:
        """
        Start a decision: the scans and rays that had come in, and its recorded takes.

        Takes recorded between decisions (offline, outside them) go with its
        first call. 决策之间记录的取帧随本次决策的第一次调用一起给出。
        """
        self.clouds, self.labels = self._clouds[:scans], self._labels[:scans]
        self.poses, self.rays = self._poses[:scans], self._rays[:rays]
        self._first, self._last, self.calls = first, last, 0

    def take_frames(self) -> list:
        """Give the frames the flight's voxel map had taken by its call of the same number."""
        self.calls += 1
        upto = min(self._first + self.calls, self._last)
        numbers = [n for t in self.record.taken[self._given:upto] for n in t]
        self._given = max(self._given, upto)
        return [(*self.record.frames[n].rays(), self.record.frames[n].free) for n in numbers]


class ReplayClassifier:
    """Gives the recorded answers (or failures) again, in order: house type, looks, outlines."""

    def __init__(self, events: Sequence[dict], marks: Optional[bool] = None) -> None:
        # marks: whether the flight's classifier could mark the target from above
        # (the record's 'marks'); None for a record without it: as its answers show.
        self.answers = [e for e in events if 'house' in e or 'house_error' in e]
        self.looks = [e for e in events if 'look' in e or 'look_error' in e]
        self.marks = [e for e in events if 'mark' in e or 'mark_error' in e]
        if marks or (marks is None and self.marks):
            self.mark_target = self._mark_target

    def _mark_target(self, *args: object, **kwargs: object) -> dict:
        if not self.marks:
            raise ReplayError('the task asked for the outline more often than the flight did')
        e = self.marks.pop(0)
        if 'mark_error' in e:
            raise RuntimeError(e['mark_error'])
        return dict(e['mark'])

    def what_is_it(self, *args: object, **kwargs: object) -> WhatIsIt:
        if not self.looks:
            raise ReplayError('the task asked what something is more often than the flight did')
        e = self.looks.pop(0)
        if 'look_error' in e:
            raise RuntimeError(e['look_error'])
        return WhatIsIt(**e['look'])

    def classify_house(self, *args: object, **kwargs: object) -> Classification:
        if not self.answers:
            raise ReplayError('the task asked what kind of house more often than the flight did')
        e = self.answers.pop(0)
        if 'house_error' in e:
            raise RuntimeError(e['house_error'])     # str() gives the message as recorded
        d = dict(e['house'])
        if d.get('unit') is not None:
            d['unit'] = tuple(tuple(p) for p in d['unit'])
        return Classification(**d)


@dataclass
class Step:
    """One decision: as recorded, and as made again."""

    number: int
    label: str
    recorded: str
    replayed: str
    same_frames: bool               # the voxel map took frames as often as in the flight

    @property
    def same(self) -> bool:
        return self.recorded == self.replayed and self.same_frames


@dataclass
class Replay:
    task: HouseTask
    steps: List[Step]
    unknown: List[str]              # recorded settings the code no longer has


def _config(cls, values: Dict, unknown: List[str]):
    """Make a settings dataclass from recorded values, leaving out names it no longer has."""
    names = {f.name for f in dataclasses.fields(cls)}
    unknown += [f'{cls.__name__}.{k}' for k in values if k not in names]
    return cls(**{k: tuple(v) if isinstance(v, list) else v
                  for k, v in values.items() if k in names})


def mission_dir(run_dir: str) -> str:
    """Return the directory holding DECISIONS: run_dir itself, or its mission/."""
    if os.path.isfile(os.path.join(run_dir, DECISIONS)):
        return run_dir
    return os.path.join(run_dir, 'mission')


def replay(run_dir: str, out_dir: str, until: Optional[int] = None,
           log: Callable[[str], None] = lambda m: None) -> Replay:
    """
    Make a recorded flight's decisions again; stop after decision until, if given.

    out_dir: where the task writes what it saves (eaves.json and the like).
    The process must convert depth with the recorded range (WUKONG_DEPTH_RANGE).
    out_dir：任务保存文件的目录。进程须使用记录时的深度量程（WUKONG_DEPTH_RANGE）。
    """
    where = mission_dir(run_dir)
    with open(os.path.join(where, DECISIONS), encoding='utf-8') as f:
        meta = json.load(f)
    depth = ReplayDepth(DepthRecord.load(os.path.join(where, DEPTH)))
    with tempfile.TemporaryDirectory(prefix='replay_world_') as tmp:
        path = os.path.join(tmp, 'map.yaml')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(meta['world_yaml'])
        if os.path.isfile(os.path.join(where, PRIOR)):
            shutil.copy(os.path.join(where, PRIOR), tmp)
        world = load_world(path)
    unknown: List[str] = []
    task = HouseTask(world, GutterRequest(**meta['request']), tuple(meta['start']), out_dir,
                     FakeJudge(), meta['instruction'],
                     cfg=_config(InspectionConfig, meta['cfg'], unknown),
                     survey=_config(SurveyConfig, meta['survey'], unknown), log=log,
                     facing=meta['facing'])
    task.explore = _config(ExploreConfig, meta['explore'], unknown)
    task.register = meta['register']
    task.gimbal = bool(meta.get('gimbal'))      # records before the gimbal had none
    task.depth = depth
    if meta.get('classifier', True):
        task.classifier = ReplayClassifier(meta['events'], meta.get('marks'))
    task.plan()
    steps: List[Step] = []
    for e in meta['events']:
        if e.get('photo') in (OVERVIEW, OVERVIEW_LEFT, OVERVIEW_RIGHT) \
                or str(e.get('photo', '')).startswith((LOOK_AT, TOP_VIEW)):
            task.on_photo(e['photo'], e['path'], tuple(e['pose']))
        if 'decide' not in e:
            continue
        depth.begin(e['scans'], e['rays'], e['takes_before'], e['takes'])
        task.down_camera = bool(e.get('down', False))   # records before it had none
        if 'gimbal' in e:                               # records before it had none
            task.gimbal = bool(e['gimbal'])
        try:
            _, _, note = task.on_decide(e['decide'], tuple(e['pose']))
        except ReplayError:
            raise
        except Exception as err:  # noqa: B902 - MissionNode flies on; so does the replay
            note = decide_error(err)
        steps.append(Step(len(steps) + 1, e['decide'], e.get('note', ''), note,
                          depth.calls == e['takes'] - e['takes_before']))
        if until is not None and len(steps) >= until:
            break
    return Replay(task, steps, unknown)
