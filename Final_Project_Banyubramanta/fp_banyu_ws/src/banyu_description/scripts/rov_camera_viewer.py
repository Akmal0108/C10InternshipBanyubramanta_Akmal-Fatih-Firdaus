#!/usr/bin/env python3
"""Activate and display live Front and Gripper ROV camera feeds from Gazebo."""

import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class RovCameraViewer(Node):
    """Subscribe to /front_camera/image_raw and /gripper_camera/image_raw and show side-by-side."""

    def __init__(self):
        super().__init__('rov_camera_viewer')
        self.declare_parameter('front_topic', '/front_camera/image_raw')
        self.declare_parameter('gripper_topic', '/gripper_camera/image_raw')
        self.declare_parameter('show_window', True)

        front_topic = self.get_parameter('front_topic').get_parameter_value().string_value
        gripper_topic = self.get_parameter('gripper_topic').get_parameter_value().string_value
        self._show_window = self.get_parameter('show_window').get_parameter_value().bool_value

        self._frames = {'front': None, 'gripper': None}
        self._counts = {'front': 0, 'gripper': 0}
        self._fps = {'front': 0.0, 'gripper': 0.0}
        self._last_fps_t = time.monotonic()
        self._window_open = self._show_window
        self._qr_text = ''
        self._qr_last_t = 0.0
        self._qr_ttl_s = 1.5

        self.create_subscription(Image, front_topic, self._make_cb('front'), 10)
        self.create_subscription(Image, gripper_topic, self._make_cb('gripper'), 10)
        self.create_subscription(String, '/vision/qr_code', self._on_qr, 10)

        self._timer = self.create_timer(0.05, self._on_display_timer)
        self.get_logger().info(
            f'ROV camera viewer aktif -> Front: {front_topic} | Gripper: {gripper_topic}'
        )

    @staticmethod
    def _img_msg_to_bgr(msg: Image) -> np.ndarray:
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding == 'rgb8':
            rgb = arr.reshape((msg.height, msg.width, 3))
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if msg.encoding == 'bgr8':
            return arr.reshape((msg.height, msg.width, 3)).copy()
        if msg.encoding == 'rgba8':
            rgba = arr.reshape((msg.height, msg.width, 4))
            return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        if msg.encoding == 'mono8':
            gray = arr.reshape((msg.height, msg.width))
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        return arr.reshape((msg.height, msg.width, -1))[:, :, :3].copy()

    def _make_cb(self, key: str):
        def _cb(msg: Image):
            try:
                self._frames[key] = self._img_msg_to_bgr(msg)
                self._counts[key] += 1
            except Exception as exc:
                self.get_logger().warn(f'Gagal decode kamera {key}: {exc}')
        return _cb

    @staticmethod
    def _placeholder(label: str, width: int = 480, height: int = 360) -> np.ndarray:
        img = np.full((height, width, 3), 30, dtype=np.uint8)
        cv2.putText(
            img, f'{label}: menunggu frame...', (24, height // 2),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 210, 230), 2, cv2.LINE_AA
        )
        return img

    def _on_qr(self, msg: String):
        if msg.data:
            self._qr_text = msg.data.strip()
            self._qr_last_t = time.monotonic()

    @staticmethod
    def _draw_hud(
        img: np.ndarray, title: str, fps: float, crosshair: bool = False, qr_badge: str = ''
    ) -> np.ndarray:
        panel = cv2.resize(img, (480, 360))
        h, w = panel.shape[:2]
        if crosshair:
            cx, cy = w // 2, h // 2
            cv2.line(panel, (cx - 14, cy), (cx + 14, cy), (80, 220, 255), 1, cv2.LINE_AA)
            cv2.line(panel, (cx, cy - 14), (cx, cy + 14), (80, 220, 255), 1, cv2.LINE_AA)
            cv2.circle(panel, (cx, cy), 4, (80, 220, 255), 1, cv2.LINE_AA)
        cv2.rectangle(panel, (0, 0), (w, 30), (18, 28, 44), -1)
        cv2.putText(
            panel, f'{title}  |  {fps:4.1f} FPS', (10, 21),
            cv2.FONT_HERSHEY_SIMPLEX, 0.54, (240, 248, 255), 1, cv2.LINE_AA
        )
        if qr_badge:
            badge_txt = f'QR: {qr_badge}'
            (tw, _), _ = cv2.getTextSize(badge_txt, cv2.FONT_HERSHEY_SIMPLEX, 0.56, 2)
            bx0 = max(250, w - tw - 18)
            cv2.rectangle(panel, (bx0, 3), (w - 6, 27), (20, 120, 45), -1)
            cv2.putText(
                panel, badge_txt, (bx0 + 6, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.56, (235, 255, 235), 2, cv2.LINE_AA
            )
        return panel

    def _on_display_timer(self):
        now = time.monotonic()
        dt = now - self._last_fps_t
        if dt >= 1.0:
            for k in ('front', 'gripper'):
                self._fps[k] = self._counts[k] / dt
                self._counts[k] = 0
            self._last_fps_t = now

        if not self._window_open:
            return

        active_qr = self._qr_text if (self._qr_text and (now - self._qr_last_t) <= self._qr_ttl_s) else ''
        front = (
            self._draw_hud(
                self._frames['front'], 'KAMERA DEPAN (FRONT)', self._fps['front'], False, active_qr
            )
            if self._frames['front'] is not None
            else self._placeholder('KAMERA DEPAN')
        )
        gripper = (
            self._draw_hud(self._frames['gripper'], 'KAMERA ATAS GRIPPER', self._fps['gripper'], True)
            if self._frames['gripper'] is not None
            else self._placeholder('KAMERA GRIPPER')
        )
        divider = np.full((360, 4, 3), (60, 90, 120), dtype=np.uint8)
        combined = np.hstack([front, divider, gripper])

        try:
            cv2.imshow('ROV Cameras - Front | Gripper', combined)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                self._window_open = False
                cv2.destroyAllWindows()
                self.get_logger().info('Jendela kamera ditutup oleh pengguna (topic kamera tetap aktif).')
        except cv2.error:
            self._window_open = False


def main(args=None):
    rclpy.init(args=args)
    node = RovCameraViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
