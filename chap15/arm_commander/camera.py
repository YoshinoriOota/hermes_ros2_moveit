#!/usr/bin/env python3
"""camera.py — /image_raw の最新フレームを保持し、要求されたら返す"""
import threading
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

class Camera(Node):
    def __init__(self, topic: str = "/image_raw"):
        super().__init__("arm_camera")
        self._bridge = CvBridge()
        self._frame = None
        self._lock = threading.Lock()
        self.create_subscription(Image, topic, self._on_image, 1)

    def _on_image(self, msg: Image) -> None:
        img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        with self._lock:
            self._frame = img # 受信のたびに最新へ差し替える

    def grab(self, timeout_sec: float = 5.0):
        """最新の1枚を返す。呼ぶたびに、新しく届く1枚を待つ"""
        with self._lock:
            self._frame = None          # 前に取った1枚を捨てる
        deadline = self.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)   # 受信を進める
            with self._lock:
                if self._frame is not None:
                    return self._frame.copy()
            if self.get_clock().now().nanoseconds > deadline:
                raise RuntimeError(
                    "/image_raw から画像が届きません。"
                    "v4l2_camera_node が起動しているか確認してください")
