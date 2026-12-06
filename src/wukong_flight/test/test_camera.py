# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The camera subscribes only while a photo is asked for (camera.Camera)."""

from types import SimpleNamespace

from rclpy.qos import qos_profile_sensor_data, ReliabilityPolicy
from wukong_flight.camera import Camera, RELIABLE_PHOTOS


class _Node:
    def __init__(self, publishers=()):
        self.subs = []
        self.publishers = [SimpleNamespace(qos_profile=SimpleNamespace(reliability=r))
                           for r in publishers]

    def create_subscription(self, msg_type, topic, callback, qos):
        sub = SimpleNamespace(topic=topic, callback=callback, qos=qos)
        self.subs.append(sub)
        return sub

    def get_publishers_info_by_topic(self, topic):
        return self.publishers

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


def test_frames_come_reliably_when_every_publisher_sends_them_so():
    # Gazebo's image bridge publishes reliably: a lost fragment of a 6 MB frame is
    # sent again. Gazebo 的图像桥可靠发布：大图丢失的分片会重发。
    node = _Node([ReliabilityPolicy.RELIABLE])
    Camera(node, '/gimbal/image_raw').warm()
    assert node.subs[0].qos is RELIABLE_PHOTOS
    # A best-effort publisher, or none found yet: best effort, which gets frames
    # from either. 有尽力而为的发布者或还没发现发布者时用尽力而为。
    for pubs in ([ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT], []):
        node = _Node(pubs)
        Camera(node).warm()
        assert node.subs[0].qos is qos_profile_sensor_data
