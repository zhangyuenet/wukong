# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Take photos from a sensor_msgs/Image topic and save them as JPEG.

Uses Pillow rather than OpenCV/cv_bridge: the apt OpenCV is built against
numpy 1.x, while PX4's setup installs numpy 2.x into ~/.local, and the two
crash together. Pillow decodes the raw rgb8/bgr8 bytes directly.
用 Pillow 而不是 OpenCV/cv_bridge：apt 的 OpenCV 依赖 numpy 1.x，而 PX4 的安装
脚本在 ~/.local 装了 numpy 2.x，两者不兼容。
"""

import math
import os
import time
from typing import Callable, Optional

from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data,
                       QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import Image

# For a topic every publisher of which is reliable. A 1920 x 1080 frame is 6 MB, sent in
# about a hundred fragments; best effort, one lost fragment loses the frame. In Gazebo,
# with the down-looking depth camera's stream added (2026-12-06), photos waited 5 to
# 10 s with no frame at 5 a second, though the node kept up, and two were never taken.
# 所有发布者都可靠时使用：一帧大图约 6 MB，分成约一百个分片；尽力而为时丢一片就丢整帧。
# Gazebo 中加上下视深度相机的数据流后，照片曾等 5 到 10 秒收不到一帧，两张没拍成。
RELIABLE_PHOTOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)

# ROS encoding -> (Pillow raw mode of the bytes, Pillow image mode)
_MODES = {'rgb8': ('RGB', 'RGB'), 'bgr8': ('BGR', 'RGB'),
          'rgba8': ('RGBA', 'RGBA'), 'bgra8': ('BGRA', 'RGBA'), 'mono8': ('L', 'L')}


def image_to_pil(msg: Image) -> PILImage.Image:
    if msg.encoding not in _MODES:
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    raw, mode = _MODES[msg.encoding]
    img = PILImage.frombytes(mode, (msg.width, msg.height), bytes(msg.data),
                             'raw', raw, msg.step)
    return img.convert('RGB')


class Camera:
    """
    Capture the next frame after a request.

    Waiting for a *new* frame, instead of saving the last one received, makes
    sure the photo shows the vehicle where it is now, settled and facing the
    target. 等待请求之后的新一帧，确保照片是飞机就位之后拍的。

    Subscribed only while photos are being taken: every 1920 x 1080 frame costs
    its deserialisation in Python whether it is kept or not, and with the forward
    and the gimbal camera streaming (2026-12-05) the callbacks fell seconds behind
    while perception ran in a worker thread; photos then timed out. A new
    subscription takes a moment to be matched, once more than the 5 s a photo may
    wait: warm() subscribes ahead (when a photo skill starts, and when the gimbal
    starts turning), and tidy(), from the node's timer, unsubscribes only after
    `idle` seconds without a photo: a decision between two photos once took the
    10 s there were before.
    只在拍照期间订阅：每帧大图不论用不用都要在 Python 里反序列化；两路相机同时推流时，
    感知线程运行期间回调曾落后好几秒，照片超时。新订阅需要时间完成匹配，曾超过拍照的
    5 秒等待：warm() 提前订阅（云台开始转动时），tidy() 在空闲 idle 秒后才退订。
    """

    def __init__(self, node: Node, topic: str = '/camera/image_raw', idle: float = 30.0,
                 now: Callable[[], float] = time.monotonic) -> None:
        self._node = node
        self._topic = topic
        self._idle = idle
        self._now = now
        self._pending: Optional[tuple] = None   # (path, callback)
        self._sub = None
        self._used = -math.inf
        self.frames = 0

    def warm(self) -> None:
        """Subscribe now, so that frames flow by the time a photo is asked for."""
        self._used = self._now()
        if self._sub is None:
            self._sub = self._node.create_subscription(Image, self._topic, self._on_image,
                                                       self._qos())

    def _qos(self) -> QoSProfile:
        """
        Reliable if every publisher of the topic is, else best effort (sensor data).

        A reliable subscription gets nothing from a best-effort publisher, as a
        camera driver's may be; best effort gets frames from either.
        订阅可靠时，尽力而为的发布者（相机驱动可能如此）发的收不到；尽力而为两种都能收。
        """
        try:
            infos = self._node.get_publishers_info_by_topic(self._topic)
        except (AttributeError, RuntimeError):
            infos = []
        if infos and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                         for i in infos):
            return RELIABLE_PHOTOS
        return qos_profile_sensor_data

    def capture(self, path: str, done: Callable[[bool, str], None]) -> None:
        """Save the next frame to path, then call done(ok, path_or_error)."""
        self._pending = (path, done)
        self.warm()

    @property
    def pending(self) -> bool:
        return self._pending is not None

    def cancel(self) -> None:
        """Forget the photo asked for: its frame will not be saved or reported."""
        self._pending = None

    def tidy(self) -> None:
        """End the subscription after `idle` seconds without a photo (call from a timer)."""
        if (self._pending is None and self._sub is not None
                and self._now() - self._used > self._idle):
            self._node.destroy_subscription(self._sub)
            self._sub = None

    def _on_image(self, msg: Image) -> None:
        self.frames += 1
        if self._pending is None:
            return
        path, done = self._pending
        self._pending = None
        self._used = self._now()
        try:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            image_to_pil(msg).save(path, quality=90)
        except (OSError, ValueError) as e:
            done(False, str(e))
            return
        done(True, path)
