#!/usr/bin/env python3
"""Lightweight multi-camera OpenCV Computer Vision node for Vaquita ROV (KKI 2026).

Pure OpenCV 5.1 (zero external DL/GPU dependencies, ultra-low CPU load):
  - Alternates front (960x720) and gripper (640x480) cameras on a 4 Hz timer.
  - 2-stage QR detection using cv2.QRCodeDetectorAruco() only:
      Stage 1: Full-frame grayscale.
      Stage 2: CLAHE + geometry-filtered bright-plate ROI (max 2 candidates,
               area 350 px^2 .. 15% of frame, aspect 0.30..3.3) -> bicubic upscale
               -> unsharp mask / Otsu.
  - Publishes real-time (VOLATILE) std_msgs/String -> /vision/qr_code ONLY when a QR
    code is actively seen in the current frame (no stale latched messages).
  - HSV color detection for safety-orange pipe (orange_pipe) & neon-yellow wall
    letter board (wall_label) -> /vision/detections (vision_msgs/Detection2DArray).
  - Annotated visualization -> /vision/debug_image (sensor_msgs/Image).
"""

import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class RovVisionNode(Node):
    """Multi-camera QR code & underwater object detector optimized for low CPU usage."""

    def __init__(self):
        super().__init__('rov_vision_node')
        self.declare_parameter('front_topic', '/front_camera/image_raw')
        self.declare_parameter('gripper_topic', '/gripper_camera/image_raw')
        self.declare_parameter('vision_rate_hz', 4.0)
        self.declare_parameter('min_pipe_area', 300.0)
        self.declare_parameter('min_label_area', 450.0)
        self.declare_parameter('max_roi_candidates', 2)
        self.declare_parameter('publish_debug_image', True)

        front_topic = self.get_parameter('front_topic').value
        gripper_topic = self.get_parameter('gripper_topic').value
        rate_hz = max(1.0, float(self.get_parameter('vision_rate_hz').value))
        self._min_pipe_area = float(self.get_parameter('min_pipe_area').value)
        self._min_label_area = float(self.get_parameter('min_label_area').value)
        self._max_rois = max(1, int(self.get_parameter('max_roi_candidates').value))
        self._pub_debug = bool(self.get_parameter('publish_debug_image').value)

        # Gunakan QRCodeDetectorAruco (primer) + fallback QRCodeDetector hanya pada ROI pelat putih
        self._qr_aruco = cv2.QRCodeDetectorAruco() if hasattr(cv2, 'QRCodeDetectorAruco') else None
        self._qr_basic = cv2.QRCodeDetector()
        self._clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        self._morph_k5 = np.ones((5, 5), np.uint8)
        self._morph_k7 = np.ones((7, 7), np.uint8)

        self._latest = {'front': None, 'gripper': None}
        self._dirty = {'front': False, 'gripper': False}
        self._cam_toggle = 0
        self._last_log_qr = ''
        self._last_log_t = 0.0

        # QoS VOLATILE (real-time): pesan QR hanya keluar saat benar-benar terlihat di kamera
        self._qr_pub = self.create_publisher(String, '/vision/qr_code', 10)
        self._det_pub = self.create_publisher(Detection2DArray, '/vision/detections', 10)
        self._debug_pub = self.create_publisher(Image, '/vision/debug_image', 10)

        self.create_subscription(Image, front_topic, self._make_cb('front'), 5)
        self.create_subscription(Image, gripper_topic, self._make_cb('gripper'), 5)
        self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)

        self.get_logger().info(
            f'rov_vision_node aktif (OpenCV {cv2.__version__}, {rate_hz:.1f} Hz bergantian) | '
            f'front={front_topic} | gripper={gripper_topic}'
        )

    def _make_cb(self, key: str):
        def _cb(msg: Image):
            self._latest[key] = msg
            self._dirty[key] = True
        return _cb

    @staticmethod
    def _img_msg_to_bgr(msg: Image) -> np.ndarray:
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
        if msg.encoding == 'bgr8':
            return arr.reshape((msg.height, msg.width, 3)).copy()
        if msg.encoding == 'rgba8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 4)), cv2.COLOR_RGBA2BGR)
        if msg.encoding == 'mono8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR)
        return arr.reshape((msg.height, msg.width, -1))[:, :, :3].copy()

    @staticmethod
    def _bgr_to_img_msg(bgr: np.ndarray, header) -> Image:
        msg = Image()
        msg.header = header
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = bgr.tobytes()
        return msg

    @staticmethod
    def _make_detection(header, class_id: str, score: float, x: int, y: int, w: int, h: int) -> Detection2D:
        det = Detection2D()
        det.header = header
        det.bbox.center.position.x = float(x + w / 2.0)
        det.bbox.center.position.y = float(y + h / 2.0)
        det.bbox.size_x = float(w)
        det.bbox.size_y = float(h)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = class_id
        hyp.hypothesis.score = float(score)
        det.results.append(hyp)
        return det

    def _decode_single(self, gray_img: np.ndarray, try_basic: bool = False):
        detectors = []
        if self._qr_aruco is not None:
            detectors.append(self._qr_aruco)
        if try_basic or self._qr_aruco is None:
            detectors.append(self._qr_basic)
        for det in detectors:
            try:
                txt, pts, _ = det.detectAndDecode(gray_img)
            except cv2.error:
                continue
            if txt:
                return txt.strip(), pts
        return '', None

    def _decode_qr_multistage(self, bgr: np.ndarray, hsv: np.ndarray):
        """2-stage low-CPU underwater QR decoder.
        Stage 1: Full-frame grayscale (QRCodeDetectorAruco).
        Stage 2: Low-saturation bright-plate ROI (white payload plate, ignoring yellow/orange/blue)
                 + CLAHE + bicubic upscale + unsharp/Otsu.
        """
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        txt, pts = self._decode_single(gray, try_basic=False)
        if txt:
            return txt, pts, 'full_gray'

        # Tahap 2: Segmentasi pelat putih/netral (saturasi rendah, kecerahan tinggi)
        # agar papan kuning, pipa oranye, & air biru tidak ikut menjadi kandidat ROI
        h_img, w_img = gray.shape
        max_area = float(h_img * w_img) * 0.15
        white_mask = cv2.inRange(hsv, np.array([0, 0, 110]), np.array([179, 95, 255]))
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, self._morph_k5)
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_CLOSE, self._morph_k7)
        contours, _ = cv2.findContours(white_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        candidates = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 300.0 or area > max_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            aspect = float(w) / max(1.0, float(h))
            if 0.30 <= aspect <= 3.30:
                candidates.append((area, x, y, w, h))

        if not candidates:
            return '', None, ''

        enh = self._clahe.apply(gray)
        candidates.sort(key=lambda item: item[0], reverse=True)
        for _, x, y, w, h in candidates[:self._max_rois]:
            pad = int(max(w, h) * 0.15)
            x0, y0 = max(0, x - pad), max(0, y - pad)
            x1, y1 = min(w_img, x + w + pad), min(h_img, y + h + pad)
            roi = enh[y0:y1, x0:x1]
            if roi.size == 0:
                continue

            min_side = max(1, min(roi.shape[:2]))
            scale = max(1.0, min(3.5, 260.0 / float(min_side)))
            up = cv2.resize(roi, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            blur = cv2.GaussianBlur(up, (0, 0), 1.2)
            sharp = cv2.addWeighted(up, 1.8, blur, -0.8, 0)

            txt, pts_roi = self._decode_single(sharp, try_basic=True)
            stage_name = 'roi_sharp'
            if not txt:
                _, otsu = cv2.threshold(sharp, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
                txt, pts_roi = self._decode_single(otsu, try_basic=True)
                stage_name = 'roi_otsu'

            if txt:
                if pts_roi is not None and len(pts_roi) > 0:
                    pts_full = pts_roi.reshape(-1, 2).astype(np.float32) / scale
                    pts_full[:, 0] += x0
                    pts_full[:, 1] += y0
                else:
                    pts_full = np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], dtype=np.float32)
                return txt, pts_full, stage_name

        return '', None, ''

    def _detect_color_targets(self, hsv: np.ndarray, header, debug: np.ndarray, dets: Detection2DArray):

        # 1) Pipa kait oranye terang (Safety Orange)
        mask_o_lo = cv2.inRange(hsv, np.array([2, 110, 80]), np.array([20, 255, 255]))
        mask_o_hi = cv2.inRange(hsv, np.array([170, 110, 80]), np.array([179, 255, 255]))
        mask_o = cv2.morphologyEx(cv2.bitwise_or(mask_o_lo, mask_o_hi), cv2.MORPH_OPEN, self._morph_k5)
        mask_o = cv2.morphologyEx(mask_o, cv2.MORPH_CLOSE, self._morph_k5)

        contours, _ = cv2.findContours(mask_o, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            if area >= self._min_pipe_area:
                x, y, w, h = cv2.boundingRect(largest)
                score = min(1.0, area / 5000.0)
                dets.detections.append(self._make_detection(header, 'orange_pipe', score, x, y, w, h))
                if debug is not None:
                    cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 140, 255), 2)
                    cv2.putText(
                        debug, f'PIPE ({score:.2f})', (x, max(20, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2, cv2.LINE_AA
                    )

        # 2) Huruf papan dinding kuning neon (wall_label_A..D)
        mask_y = cv2.inRange(hsv, np.array([22, 100, 90]), np.array([38, 255, 255]))
        mask_y = cv2.morphologyEx(mask_y, cv2.MORPH_OPEN, self._morph_k5)
        mask_y = cv2.morphologyEx(mask_y, cv2.MORPH_CLOSE, self._morph_k5)

        contours_y, _ = cv2.findContours(mask_y, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours_y:
            largest_y = max(contours_y, key=cv2.contourArea)
            area_y = cv2.contourArea(largest_y)
            if area_y >= self._min_label_area:
                x, y, w, h = cv2.boundingRect(largest_y)
                score_y = min(1.0, area_y / 7000.0)
                dets.detections.append(self._make_detection(header, 'wall_label', score_y, x, y, w, h))
                if debug is not None:
                    cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 255, 255), 2)
                    cv2.putText(
                        debug, f'WALL_LABEL ({score_y:.2f})', (x, max(20, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA
                    )

    def _pick_camera_for_tick(self):
        """Alternate front/gripper each tick so only ONE camera is decoded per tick (50% less CPU)."""
        order = ('front', 'gripper') if (self._cam_toggle % 2 == 0) else ('gripper', 'front')
        self._cam_toggle += 1
        for key in order:
            if self._dirty[key] and self._latest[key] is not None:
                return key
        return None

    def _on_timer(self):
        cam_key = self._pick_camera_for_tick()
        if cam_key is None:
            return

        msg = self._latest[cam_key]
        self._dirty[cam_key] = False
        try:
            bgr = self._img_msg_to_bgr(msg)
        except Exception as exc:
            self.get_logger().warn(f'Gagal decode kamera {cam_key}: {exc}')
            return

        debug = bgr.copy() if self._pub_debug else None
        dets = Detection2DArray()
        dets.header = msg.header
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        # 1) Deteksi QR real-time pada kamera terpilih di tick ini
        qr_text, qr_pts, qr_stage = self._decode_qr_multistage(bgr, hsv)
        if qr_text:
            qr_msg = String()
            qr_msg.data = qr_text
            self._qr_pub.publish(qr_msg)
            now_m = time.monotonic()
            if qr_text != self._last_log_qr or (now_m - self._last_log_t) > 2.0:
                self._last_log_qr = qr_text
                self._last_log_t = now_m
                self.get_logger().info(
                    f'QR terdeteksi: "{qr_text}" (kamera={cam_key.upper()}, metode={qr_stage})'
                )
            if qr_pts is not None and len(qr_pts) > 0:
                pts = qr_pts.reshape(-1, 2).astype(np.int32)
                x, y, w, h = cv2.boundingRect(pts)
                dets.detections.append(self._make_detection(msg.header, f'qr:{qr_text}', 1.0, x, y, w, h))
                if debug is not None:
                    cv2.polylines(debug, [pts], True, (0, 255, 0), 3)
                    cv2.putText(
                        debug, f'QR [{cam_key.upper()}/{qr_stage}]: {qr_text}', (x, max(24, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA
                    )

        # 2) Deteksi pipa oranye & papan huruf kuning (diprioritaskan dari kamera depan)
        if cam_key == 'front':
            self._detect_color_targets(hsv, msg.header, debug, dets)

        self._det_pub.publish(dets)
        if debug is not None:
            self._debug_pub.publish(self._bgr_to_img_msg(debug, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = RovVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
