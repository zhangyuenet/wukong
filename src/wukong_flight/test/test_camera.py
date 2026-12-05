# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The camera subscribes only while a photo is asked for (camera.Camera)."""

from types import SimpleNamespace

from wukong_flight.camera import Camera


class _Node:
    def __init__(self):
        self.subs = []

    def create_subscription(self, msg_type, topic, callback, qos):
        sub = SimpleNamespace(topic=topic, callback=callback)
        self.subs.append(sub)
        return sub

    def destroy_subscription(self, sub):
        self.subs.remove(sub)


def _frame():
    return SimpleNamespace(encoding='rgb8', width=2, height=1, step=6, data=bytes(6))


def test_subscribed_while_photos_are_taken_only(tmp_path):
    node = _Node()
    clock = [0.0]
    cam = Camera(node, '/gimbal/image_raw', idle=10.0, now=lambda: clock[0])
    assert node.subs == []                       # no stream to deserialise while idle
    cam.warm()                                   # the gimbal starts turning
    assert [s.topic for s in node.subs] == ['/gimbal/image_raw']
    got = []
    clock[0] = 3.0
    cam.capture(str(tmp_path / 'a.jpg'), lambda ok, info: got.append(ok))
    assert len(node.subs) == 1 and cam.pending   # the same subscription
    node.subs[0].callback(_frame())
    assert got == [True] and not cam.pending
    clock[0] = 12.0
    cam.tidy()
    assert len(node.subs) == 1                   # kept for the next photo
    clock[0] = 13.5
    cam.tidy()
    assert node.subs == []


def test_a_cancelled_photo_is_not_saved_from_a_late_frame(tmp_path):
    node = _Node()
    cam = Camera(node)
    got = []
    cam.capture(str(tmp_path / 'late.jpg'), lambda ok, info: got.append(ok))
    callback = node.subs[0].callback
    cam.cancel()
    callback(_frame())
    assert got == [] and not (tmp_path / 'late.jpg').exists()
