#!/usr/bin/env python3
import glob
import os
import re
import threading

import cv2
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker


COLOR_PRESETS_HSV = {
    'red': [
        ((0, 130, 80), (10, 255, 255)),
        ((165, 130, 80), (180, 255, 255)),
    ],
    'green': [
        ((36, 90, 60), (86, 255, 255)),
    ],
    'blue': [
        ((95, 110, 60), (132, 255, 255)),
    ],
    'yellow': [
        ((18, 120, 80), (34, 255, 255)),
    ],
}

COLOR_RGB = {
    'red': (0.92, 0.18, 0.18),
    'green': (0.18, 0.85, 0.25),
    'blue': (0.18, 0.45, 0.95),
    'yellow': (0.95, 0.85, 0.15),
}

COLOR_BGR_DRAW = {
    'red': (40, 40, 240),
    'green': (50, 220, 50),
    'blue': (240, 120, 40),
    'yellow': (30, 220, 245),
}


class CameraDriverNode(Node):
    """Logitech C270 V4L2 driver + HSV color detector + angled-view 4-point Homography."""

    def __init__(self):
        super().__init__('mearm_camera_driver')

        # -1 = automatically locate Logitech C270 (skips OBS/v4l2loopback Virtual Cameras)
        self.declare_parameter('device_id', -1)
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('jpeg_quality', 75)
        self.declare_parameter('target_color', 'any')
        self.declare_parameter('min_contour_area_px', 150.0)
        self.declare_parameter('max_contour_area_px', 80000.0)
        self.declare_parameter('contact_y_ratio', 0.68)
        self.declare_parameter('pick_z_mm', 80.0)
        self.declare_parameter('ema_alpha', 0.45)
        self.declare_parameter('show_gui', False)
        self.declare_parameter('calibrate_gui', False)

        self.declare_parameter(
            'calib_pixel_points',
            [410.0, 258.0, 424.0, 158.0, 474.0, 155.0, 462.0, 261.0],
        )
        self.declare_parameter(
            'calib_world_xy_mm',
            [-55.0, 140.0, 55.0, 140.0, 55.0, 95.0, -55.0, 95.0],
        )
        self.declare_parameter('workspace_x_limits_mm', [-60.0, 60.0])
        self.declare_parameter('workspace_y_limits_mm', [90.0, 145.0])

        self.device_id = int(self.get_parameter('device_id').value)
        self.width = int(self.get_parameter('frame_width').value)
        self.height = int(self.get_parameter('frame_height').value)
        self.fps = max(1.0, float(self.get_parameter('fps').value))
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self.target_color = str(self.get_parameter('target_color').value).lower()
        self.min_area = float(self.get_parameter('min_contour_area_px').value)
        self.max_area = float(self.get_parameter('max_contour_area_px').value)
        self.contact_y_ratio = float(self.get_parameter('contact_y_ratio').value)
        self.pick_z_mm = float(self.get_parameter('pick_z_mm').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)
        self.calibrate_gui = bool(self.get_parameter('calibrate_gui').value)
        self.show_gui = bool(self.get_parameter('show_gui').value) or self.calibrate_gui
        self.ws_x_lim = list(self.get_parameter('workspace_x_limits_mm').value)
        self.ws_y_lim = list(self.get_parameter('workspace_y_limits_mm').value)

        px_flat = list(self.get_parameter('calib_pixel_points').value)
        xy_flat = list(self.get_parameter('calib_world_xy_mm').value)
        self.calib_px = np.array(px_flat, dtype=np.float32).reshape(4, 2)
        self.calib_xy = np.array(xy_flat, dtype=np.float32).reshape(4, 2)
        self.homography = self._compute_homography(self.calib_px, self.calib_xy)

        self._clicked_pts = []
        self._smoothed_xy = None
        self._smoothed_color = None
        self._marker_visible = False
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._running = True

        self.raw_img_pub = self.create_publisher(
            Image, '/camera/image_raw', qos_profile_sensor_data
        )
        self.raw_comp_pub = self.create_publisher(
            CompressedImage, '/camera/image_raw/compressed', qos_profile_sensor_data
        )
        self.dbg_img_pub = self.create_publisher(
            Image, '/camera/debug_image', qos_profile_sensor_data
        )
        self.dbg_comp_pub = self.create_publisher(
            CompressedImage, '/camera/debug_image/compressed', qos_profile_sensor_data
        )
        self.obj_pub = self.create_publisher(PointStamped, '/mearm/detected_object', 10)
        self.color_pub = self.create_publisher(String, '/mearm/detected_color', 10)
        self.marker_pub = self.create_publisher(Marker, '/mearm/detected_object_marker', 10)

        self.color_sub = self.create_subscription(
            String, '/mearm/target_color', self._target_color_cb, 10
        )

        self.dev_path, self.cap = self._open_c270()
        if self.cap is not None and self.cap.isOpened():
            self._reader_thread = threading.Thread(target=self._capture_loop, daemon=True)
            self._reader_thread.start()

        if self.show_gui:
            self._win_name = (
                'MeArm C270 Calibration' if self.calibrate_gui else 'MeArm C270 Vision'
            )
            cv2.namedWindow(self._win_name, cv2.WINDOW_AUTOSIZE)
            if self.calibrate_gui:
                cv2.setMouseCallback(self._win_name, self._on_mouse_click)
                self.get_logger().info(
                    'Calibration GUI active! Click 4 desk corners in order: '
                    '1:Far-Left, 2:Far-Right, 3:Near-Right, 4:Near-Left.'
                )

        self.timer = self.create_timer(1.0 / self.fps, self._process_latest_frame)

    @staticmethod
    def _read_v4l_name(idx: int) -> str:
        name_file = f'/sys/class/video4linux/video{idx}/name'
        if os.path.exists(name_file):
            try:
                with open(name_file, 'r', encoding='utf-8') as f:
                    return f.read().strip()
            except OSError:
                pass
        return ''

    def _resolve_camera_candidates(self):
        candidates = []

        # 1. Explicit device_id if requested and NOT a v4l2loopback Virtual Camera
        if self.device_id >= 0:
            vname = self._read_v4l_name(self.device_id)
            if 'virtual' in vname.lower():
                self.get_logger().warn(
                    f'/dev/video{self.device_id} is "{vname}" (Virtual Camera). '
                    'Auto-detecting Logitech C270 instead...'
                )
            else:
                candidates.append(f'/dev/video{self.device_id}')

        # 2. Persistent udev symlink for Logitech C270 primary capture stream
        for path in sorted(glob.glob('/dev/v4l/by-id/*C270*-video-index0')):
            real = os.path.realpath(path)
            if real not in candidates:
                candidates.append(real)

        # 3. Scan /sys/class/video4linux for C270 first, then other real cameras
        c270_devs = []
        other_devs = []
        for sys_dir in sorted(glob.glob('/sys/class/video4linux/video*')):
            base = os.path.basename(sys_dir)
            if not base.startswith('video') or not base[5:].isdigit():
                continue
            idx = int(base[5:])
            vname = self._read_v4l_name(idx)
            low = vname.lower()
            if 'virtual' in low or 'bcm2835' in low or 'rpivid' in low:
                continue
            dev = f'/dev/video{idx}'
            if 'c270' in low:
                c270_devs.append(dev)
            else:
                other_devs.append(dev)

        for dev in c270_devs + other_devs:
            if dev not in candidates:
                candidates.append(dev)

        return candidates

    def _open_c270(self):
        for dev in self._resolve_camera_candidates():
            if not os.path.exists(dev):
                continue
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                continue

            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)

            ok, test_frame = cap.read()
            if ok and test_frame is not None:
                h, w = test_frame.shape[:2]
                with self._frame_lock:
                    self._latest_frame = test_frame
                self.get_logger().info(
                    f'Opened camera {dev} ({w}x{h} MJPG, process rate {self.fps:.0f}Hz, '
                    f'color={self.target_color}).'
                )
                return dev, cap
            cap.release()

        self.get_logger().error(
            'Could not open Logitech C270 or any working V4L2 camera! Check USB plug.'
        )
        return None, None

    def _capture_loop(self):
        """Continuously drain camera frames in background so V4L2 never stalls rclpy."""
        while self._running and self.cap is not None and self.cap.isOpened():
            ok, frame = self.cap.read()
            if ok and frame is not None:
                with self._frame_lock:
                    self._latest_frame = frame

    @staticmethod
    def _compute_homography(px_pts: np.ndarray, xy_pts: np.ndarray) -> np.ndarray:
        h_mat, _ = cv2.findHomography(px_pts, xy_pts)
        return h_mat

    def pixel_to_desk_xy(self, u: float, v: float):
        if self.homography is None:
            return None
        pt = np.array([[[float(u), float(v)]]], dtype=np.float32)
        mapped = cv2.perspectiveTransform(pt, self.homography)
        return float(mapped[0, 0, 0]), float(mapped[0, 0, 1])

    def _target_color_cb(self, msg: String):
        req = msg.data.strip().lower()
        if req in ('', 'any', 'all') or req in COLOR_PRESETS_HSV:
            self.target_color = 'any' if req in ('', 'any', 'all') else req
            self._smoothed_xy = None
            self.get_logger().info(f'Active detection color filter -> {self.target_color}')

    def _on_mouse_click(self, event, x, y, _flags, _param):
        if event == cv2.EVENT_RBUTTONDOWN:
            self._clicked_pts.clear()
            self.get_logger().info('Cleared clicked points. Click Corner 1/4 again.')
            return
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        # Guard against accidental rapid double-clicks on the same spot
        if self._clicked_pts:
            lx, ly = self._clicked_pts[-1]
            if (x - lx) ** 2 + (y - ly) ** 2 < 144:
                return
        self._clicked_pts.append([float(x), float(y)])
        idx = len(self._clicked_pts)
        target_xy = self.calib_xy[idx - 1]
        self.get_logger().info(
            f'Clicked corner {idx}/4 at pixel ({x}, {y}) -> '
            f'maps to desk ({target_xy[0]:.0f}, {target_xy[1]:.0f}) mm'
        )
        if len(self._clicked_pts) == 4:
            cand = np.array(self._clicked_pts, dtype=np.float32)
            quad_area = cv2.contourArea(cand.astype(np.int32))
            if quad_area < 400.0:
                self.get_logger().warn(
                    f'Ignored degenerate calibration box (area={quad_area:.0f}px²). '
                    'Click 4 distinct desk corners.'
                )
                self._clicked_pts.clear()
                return
            self.calib_px = cand
            self.homography = self._compute_homography(self.calib_px, self.calib_xy)
            flat_str = ', '.join(f'{v:.1f}' for v in self.calib_px.flatten())
            self.get_logger().info(
                f'Homography updated! Press "s" in camera window to save, or paste into YAML:\n'
                f'    calib_pixel_points: [{flat_str}]'
            )
            self._clicked_pts.clear()

    def _save_calibration_to_yaml(self):
        flat_str = ', '.join(f'{v:.1f}' for v in self.calib_px.flatten())
        new_line = f'    calib_pixel_points: [{flat_str}]'
        saved_paths = []
        candidate_yamls = [
            os.path.join(os.getcwd(), 'src', 'mearm_control', 'config', 'mearm_params.yaml'),
            os.path.join(
                os.getcwd(), 'install', 'mearm_control', 'share',
                'mearm_control', 'config', 'mearm_params.yaml'
            ),
        ]
        for ypath in candidate_yamls:
            if os.path.exists(ypath):
                with open(ypath, 'r', encoding='utf-8') as f:
                    txt = f.read()
                updated = re.sub(r'^\s*calib_pixel_points:\s*\[.*?\]', new_line, txt, flags=re.M)
                with open(ypath, 'w', encoding='utf-8') as f:
                    f.write(updated)
                saved_paths.append(ypath)
        if saved_paths:
            self.get_logger().info(f'Saved [{flat_str}] to: {", ".join(saved_paths)}')
        else:
            self.get_logger().info(f'Paste into mearm_params.yaml:\n{new_line}')

    def _build_roi_mask(self, shape_hw):
        roi = np.zeros(shape_hw, dtype=np.uint8)
        quad = self.calib_px.astype(np.int32).reshape((-1, 1, 2))
        cv2.fillPoly(roi, [quad], 255)
        # Small 8px margin so objects touching the boundary line are still cleanly segmented
        pad_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (17, 17))
        return cv2.dilate(roi, pad_kernel)

    def _detect_best_object(self, bgr_frame: np.ndarray):
        blurred = cv2.GaussianBlur(bgr_frame, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        roi_mask = self._build_roi_mask(hsv.shape[:2])

        candidate_colors = (
            list(COLOR_PRESETS_HSV.keys())
            if self.target_color == 'any'
            else [self.target_color]
        )

        best = None
        best_area = 0.0

        for cname in candidate_colors:
            ranges = COLOR_PRESETS_HSV.get(cname, [])
            if not ranges:
                continue
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))

            # Strictly restrict detection to the calibrated desk pickup zone
            mask = cv2.bitwise_and(mask, roi_mask)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < self.min_area or area > self.max_area:
                    continue
                bx, by, bw, bh = cv2.boundingRect(cnt)
                moments = cv2.moments(cnt)
                if moments['m00'] <= 1e-5:
                    continue
                cx = moments['m10'] / moments['m00']
                contact_u = cx
                contact_v = by + bh * self.contact_y_ratio

                xy = self.pixel_to_desk_xy(contact_u, contact_v)
                if xy is None:
                    continue
                wx, wy = xy
                if not (self.ws_x_lim[0] <= wx <= self.ws_x_lim[1]):
                    continue
                if not (self.ws_y_lim[0] <= wy <= self.ws_y_lim[1]):
                    continue

                if area > best_area:
                    best_area = area
                    best = {
                        'color': cname,
                        'bbox': (bx, by, bw, bh),
                        'contact_px': (int(round(contact_u)), int(round(contact_v))),
                        'world_xy': (wx, wy),
                        'contour': cnt,
                    }

        return best

    def _publish_image_pair(self, frame: np.ndarray, stamp, raw_pub, comp_pub):
        if raw_pub.get_subscription_count() > 0:
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = 'camera_link'
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = 'bgr8'
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = frame.tobytes()
            raw_pub.publish(msg)

        if comp_pub.get_subscription_count() > 0:
            ok, enc = cv2.imencode(
                '.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
            )
            if ok:
                cmsg = CompressedImage()
                cmsg.header.stamp = stamp
                cmsg.header.frame_id = 'camera_link'
                cmsg.format = 'jpeg'
                cmsg.data = enc.tobytes()
                comp_pub.publish(cmsg)

    def _publish_rviz_marker(self, stamp, wx_mm: float, wy_mm: float, color_name: str):
        mk = Marker()
        mk.header.stamp = stamp
        mk.header.frame_id = 'base_link'
        mk.ns = 'detected_object'
        mk.id = 0
        mk.type = Marker.CUBE
        mk.action = Marker.ADD
        mk.pose.position.x = wx_mm / 1000.0
        mk.pose.position.y = wy_mm / 1000.0
        mk.pose.position.z = (self.pick_z_mm / 1000.0) * 0.5
        mk.pose.orientation.w = 1.0
        mk.scale.x = 0.022
        mk.scale.y = 0.022
        mk.scale.z = max(0.018, self.pick_z_mm / 1000.0)
        r, g, b = COLOR_RGB.get(color_name, (0.9, 0.5, 0.1))
        mk.color.r = float(r)
        mk.color.g = float(g)
        mk.color.b = float(b)
        mk.color.a = 0.90
        self.marker_pub.publish(mk)
        self._marker_visible = True

    def _clear_rviz_marker(self, stamp):
        if not self._marker_visible:
            return
        mk = Marker()
        mk.header.stamp = stamp
        mk.header.frame_id = 'base_link'
        mk.ns = 'detected_object'
        mk.id = 0
        mk.action = Marker.DELETE
        self.marker_pub.publish(mk)
        self._marker_visible = False

    def _process_latest_frame(self):
        with self._frame_lock:
            frame = None if self._latest_frame is None else self._latest_frame.copy()

        if frame is None:
            return

        stamp = self.get_clock().now().to_msg()
        self._publish_image_pair(frame, stamp, self.raw_img_pub, self.raw_comp_pub)

        det = self._detect_best_object(frame)

        if det is not None:
            raw_x, raw_y = det['world_xy']
            cname = det['color']
            if self._smoothed_xy is None or self._smoothed_color != cname:
                sx, sy = raw_x, raw_y
            else:
                a = self.ema_alpha
                sx = a * raw_x + (1.0 - a) * self._smoothed_xy[0]
                sy = a * raw_y + (1.0 - a) * self._smoothed_xy[1]
            self._smoothed_xy = (sx, sy)
            self._smoothed_color = cname

            pt = PointStamped()
            pt.header.stamp = stamp
            pt.header.frame_id = 'base_link'
            pt.point.x = float(sx)
            pt.point.y = float(sy)
            pt.point.z = float(self.pick_z_mm)
            self.obj_pub.publish(pt)

            c_msg = String()
            c_msg.data = cname
            self.color_pub.publish(c_msg)

            self._publish_rviz_marker(stamp, sx, sy, cname)
        else:
            self._smoothed_xy = None
            self._smoothed_color = None
            self._clear_rviz_marker(stamp)

        need_dbg = (
            self.show_gui
            or self.dbg_img_pub.get_subscription_count() > 0
            or self.dbg_comp_pub.get_subscription_count() > 0
        )
        if need_dbg:
            dbg = frame.copy()
            # Dim background outside the calibrated pickup zone so active ROI is unmistakable
            roi_vis = np.zeros(dbg.shape[:2], dtype=np.uint8)
            quad = self.calib_px.astype(np.int32).reshape((-1, 1, 2))
            cv2.fillPoly(roi_vis, [quad], 255)
            outside = roi_vis == 0
            dbg[outside] = (dbg[outside].astype(np.float32) * 0.45).astype(np.uint8)

            cv2.polylines(dbg, [quad], isClosed=True, color=(0, 230, 255), thickness=2)
            for i, (px, py) in enumerate(self.calib_px.astype(int)):
                wx, wy = self.calib_xy[i]
                cv2.circle(dbg, (px, py), 5, (0, 220, 255), -1)
                cv2.putText(
                    dbg, f'P{i+1}({wx:.0f},{wy:.0f})', (px + 6, py - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 220, 255), 1, cv2.LINE_AA
                )

            for cx_click, cy_click in self._clicked_pts:
                cv2.circle(dbg, (int(cx_click), int(cy_click)), 6, (0, 0, 255), -1)

            if det is not None and self._smoothed_xy is not None:
                bx, by, bw, bh = det['bbox']
                cu, cv = det['contact_px']
                sx, sy = self._smoothed_xy
                cname = det['color']
                draw_col = COLOR_BGR_DRAW.get(cname, (0, 255, 0))
                cv2.rectangle(dbg, (bx, by), (bx + bw, by + bh), draw_col, 2)
                cv2.drawMarker(dbg, (cu, cv), (255, 255, 255), cv2.MARKER_CROSS, 14, 2)
                label = f'{cname.upper()} ({sx:.0f}, {sy:.0f}, {self.pick_z_mm:.0f}mm)'
                cv2.putText(
                    dbg, label, (bx, max(20, by - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, draw_col, 2, cv2.LINE_AA
                )

            self._publish_image_pair(dbg, stamp, self.dbg_img_pub, self.dbg_comp_pub)
            if self.show_gui:
                if self.calibrate_gui:
                    next_idx = len(self._clicked_pts)
                    tx, ty = self.calib_xy[next_idx]
                    hud = (
                        f'Click P{next_idx + 1}/4: ({tx:.0f}, {ty:.0f}mm) | '
                        'Right-Click/R: Reset | S: Save YAML'
                    )
                else:
                    hud = (
                        f'ACTIVE PICK ZONE ONLY (filter={self.target_color}) | '
                        'Place red/green/yellow block inside yellow box'
                    )
                cv2.rectangle(dbg, (0, 0), (dbg.shape[1], 28), (25, 25, 25), -1)
                cv2.putText(
                    dbg, hud, (8, 19),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 240, 255), 1, cv2.LINE_AA
                )
                cv2.imshow(self._win_name, dbg)
                key = cv2.waitKey(1) & 0xFF
                if self.calibrate_gui:
                    if key in (ord('r'), ord('R')):
                        self._clicked_pts.clear()
                        self.get_logger().info('Reset clicked corners.')
                    elif key in (ord('s'), ord('S')):
                        self._save_calibration_to_yaml()

    def shutdown(self):
        self._running = False
        if hasattr(self, '_reader_thread') and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        if self.show_gui:
            cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraDriverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
