"""카메라 차선 추종 ROS 2 노드."""

import csv
import math
import os
import threading
import time
from collections import deque
from datetime import datetime

import cv2
import numpy as np
from ackermann_msgs.msg import AckermannDrive
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from .lane_segmentation import segment_lanes

from .drive_common import (
    COMMAND_TOPIC, DRIVE_PERIOD, LOG_DIR, MAX_STEER_RAD,
    WHEELBASE, publish_stop, rad_to_hw, run_controller,
)

V_CAMERA_TOPIC = '/zed/zed_node/rgb/image_rect_color'
V_CAR_CENTER_OFFSET_PX  = 0
V_ROI_TOP_RATIO         = 0.35
V_CAR_MASK_BOTTOM_RATIO = 0.25
V_CAR_MASK_WIDTH_RATIO  = 0.40
V_PIX_PER_M             = 120.0

V_LOOKAHEAD_GAIN = 4.0
V_LOOKAHEAD_MIN  = 1.5
V_LOOKAHEAD_MAX  = 2.5

V_SPEED_STRAIGHT  = 0.2
V_SPEED_CURVE_MIN = 0.2
V_SPEED_CRAWL     = 0.2
V_CURVE_THRESH_DEG = 7.0
V_CURVE_SLOW_RATIO = 0.5

V_N_SLICES            = 12
V_MIN_PIXELS_PER_SIDE = 5
V_HALF_W_BUF_SIZE = 60
V_HALF_W_DEFAULT  = 150
V_HALF_W_MIN      =  40
V_HALF_W_MAX      = 350

V_KF_Q_X   = 8.0
V_KF_Q_DX  = 4.0
V_KF_R_LEFT   = 15.0
V_KF_R_RIGHT  = 15.0
V_KF_R_CENTER = 10.0
V_KF_P_INIT   = 200.0
V_KF_MAX_COASTING = 15

V_ADAPTIVE_MID_ALPHA      = 0.25
V_ADAPTIVE_MID_MAX_OFFSET = 130
V_CONFIRM_FRAMES       = 3
V_NO_LANE_EMERG_FRAMES = 100
V_RECOVERY_STEER_RATIO = 0.65
V_QUALITY_FULL = 0.40
V_QUALITY_MIN  = 0.15
V_EMG_DIST_M   = 0.50
V_EMG_FOV_DEG  = 20.0
V_DET_TIMEOUT  = 3.0
V_PROCESS_PERIOD = 0.03

V_DEBUG_LOG_ENABLED = True
V_DEBUG_LOG_DIR     = str(LOG_DIR)


class SliceKalmanFilter:
    def __init__(self, init_x: float):
        self.x = np.array([[init_x], [0.0]], dtype=np.float64)
        self.P = np.eye(2) * V_KF_P_INIT
        self.F = np.array([[1.0, 1.0], [0.0, 1.0]], dtype=np.float64)
        self.H = np.array([[1.0, 0.0]], dtype=np.float64)
        self.Q = np.array([[V_KF_Q_X, 0.0], [0.0, V_KF_Q_DX]], dtype=np.float64)
        self.coasting_frames = 0
        self.initialized = True

    def predict(self):
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        self.coasting_frames += 1

    def update(self, z: float, r: float):
        R = np.array([[r]], dtype=np.float64)
        S = self.H @ self.P @ self.H.T + R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        y = np.array([[z]]) - self.H @ self.x
        self.x = self.x + K @ y
        self.P = (np.eye(2) - K @ self.H) @ self.P
        self.coasting_frames = 0

    @property
    def cx(self): return float(self.x[0, 0])
    @property
    def dcx(self): return float(self.x[1, 0])
    @property
    def uncertainty(self): return float(self.P[0, 0])
    def is_reliable(self): return self.coasting_frames <= V_KF_MAX_COASTING


class LaneStateMachine:
    BOTH = 'BOTH'; LEFT_ONLY = 'LEFT_ONLY'
    RIGHT_ONLY = 'RIGHT_ONLY'; NO_LANE = 'NO_LANE'

    def __init__(self):
        self.state = self.NO_LANE
        self._pending = self.NO_LANE
        self._pending_cnt = 0
        self.lost_side = None
        self.no_lane_frames = 0

    def update(self, left: bool, right: bool) -> str:
        if left and right:   obs = self.BOTH
        elif left:           obs = self.LEFT_ONLY
        elif right:          obs = self.RIGHT_ONLY
        else:                obs = self.NO_LANE

        if obs == self._pending: self._pending_cnt += 1
        else: self._pending = obs; self._pending_cnt = 1

        if self._pending_cnt >= V_CONFIRM_FRAMES:
            prev = self.state; self.state = obs
            if prev == self.BOTH:
                if self.state == self.LEFT_ONLY:    self.lost_side = 'right'
                elif self.state == self.RIGHT_ONLY: self.lost_side = 'left'

        if obs == self.NO_LANE: self.no_lane_frames += 1
        else:                   self.no_lane_frames  = 0
        return self.state


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_driver')
        self.pub_cmd = self.create_publisher(AckermannDrive, COMMAND_TOPIC, 10)
        self.vision_cmd = AckermannDrive()
        self.latest_scan = None
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self._init_vision()
        self.create_timer(DRIVE_PERIOD, self._drive_timer)
        self.create_timer(V_PROCESS_PERIOD, self._vision_process)

    def _scan_cb(self, msg):
        self.latest_scan = msg

    def _drive_timer(self):
        emergency = self._vision_check_emergency()
        timeout = (time.time() - self.v_last_det_time) > V_DET_TIMEOUT
        no_lane = self.v_lane_sm.no_lane_frames >= V_NO_LANE_EMERG_FRAMES
        if emergency or timeout or no_lane:
            self.pub_cmd.publish(AckermannDrive())
        else:
            self.pub_cmd.publish(self.vision_cmd)

    def _init_vision(self):
        self.v_bridge = CvBridge()

        self.sub_img = self.create_subscription(
            Image, V_CAMERA_TOPIC, self._vision_img_cb, 1)
        self.pub_vis = self.create_publisher(Image, '/vision/lane_image', 1)

        # Vision 상태
        self.v_target_steer_hw = 0.0
        self.v_target_speed    = 0.0
        self.v_last_det_time   = time.time()

        self.v_img_h = self.v_img_w = self.v_roi_y = self.v_car_mask = None
        self.v_lane_sm     = LaneStateMachine()
        self.v_half_w_buf  = deque([V_HALF_W_DEFAULT] * 10, maxlen=V_HALF_W_BUF_SIZE)
        self.v_last_valid_steer_rad = 0.0
        self.v_kf: dict[int, SliceKalmanFilter] = {}
        self.v_adaptive_mid = None

        self.v_frame_lock    = threading.Lock()
        self.v_latest_img    = None
        self.v_latest_header = None
        self.v_processing    = False

        # 디버그 변수
        self.v_dbg_lane_pts  = []
        self.v_dbg_left_pts  = []
        self.v_dbg_right_pts = []
        self.v_dbg_lookahead = None
        self.v_dbg_quality   = 0.0
        self.v_dbg_curv      = 0.0
        self.v_dbg_alpha_deg = 0.0
        self.v_dbg_ld_m      = 0.0
        self.v_dbg_half_w    = V_HALF_W_DEFAULT
        self.v_dbg_adaptive_mid = 0
        self.v_dbg_raw_steer_rad     = 0.0
        self.v_dbg_blended_steer_rad = 0.0
        self.v_dbg_steer_hw          = 0.0
        self.v_dbg_kf_uncertainty    = []
        self.v_frame_count = 0
        self.v_ctrl_mode = 'RECOVERY'

        # CSV 로거
        self.v_csv_file = self.v_csv_writer = None
        if V_DEBUG_LOG_ENABLED:
            os.makedirs(V_DEBUG_LOG_DIR, exist_ok=True)
            ts = datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(V_DEBUG_LOG_DIR, f'vision_{ts}.csv')
            self.v_csv_file = open(path, 'w', newline='')
            self.v_csv_writer = csv.writer(self.v_csv_file)
            self.v_csv_writer.writerow([
                'frame','timestamp','ctrl_mode','lane_state','lost_side',
                'adaptive_mid','half_w','quality','num_center_pts',
                'cx0','cy0','cx1','cy1','cx2','cy2','kf_uncertainty_avg',
                'lookahead_m','alpha_deg','curvature',
                'raw_steer_deg','blended_steer_deg','steer_hw','target_speed'])

    def _vision_img_cb(self, msg):
        try:
            img = self.v_bridge.imgmsg_to_cv2(msg, 'bgr8')
            with self.v_frame_lock:
                self.v_latest_img = img
                self.v_latest_header = msg.header
        except Exception:
            pass

    def _vision_process(self):
        if self.v_processing:
            return
        with self.v_frame_lock:
            if self.v_latest_img is None:
                return
            img = self.v_latest_img.copy()
            header = self.v_latest_header
        self.v_processing = True
        try:
            self._vision_process_frame(img, header)
        except Exception as e:
            self.get_logger().error(f"Vision 에러: {e}", throttle_duration_sec=1.0)
        finally:
            self.v_processing = False

    def _vision_process_frame(self, img, header):
        lane_raw = segment_lanes(img)

        if self.v_img_h is None:
            self.v_img_h = img.shape[0]; self.v_img_w = img.shape[1]
            self.v_roi_y = int(self.v_img_h * V_ROI_TOP_RATIO)
            self.v_car_mask = np.ones((self.v_img_h, self.v_img_w), dtype=np.uint8) * 255
            ct = int(self.v_img_h * (1.0 - V_CAR_MASK_BOTTOM_RATIO))
            cl = int(self.v_img_w * (0.5 - V_CAR_MASK_WIDTH_RATIO / 2))
            cr = int(self.v_img_w * (0.5 + V_CAR_MASK_WIDTH_RATIO / 2))
            self.v_car_mask[ct:, cl:cr] = 0
            self.v_adaptive_mid = float(self.v_img_w // 2 + V_CAR_CENTER_OFFSET_PX)

        lane_raw    = cv2.bitwise_and(lane_raw, self.v_car_mask)
        lane_in_roi = bool(lane_raw[self.v_roi_y:, :].any())

        center_pts, quality, left_det, right_det = \
            self._vision_kalman_tracking(lane_raw, lane_in_roi)

        self.v_lane_sm.update(left_det, right_det)
        self.v_dbg_quality = quality

        if len(center_pts) >= 2 and quality >= V_QUALITY_MIN:
            self.v_last_det_time = time.time()
            raw_steer_rad = self._vision_pure_pursuit(center_pts)
            self.v_dbg_raw_steer_rad = raw_steer_rad

            if quality >= V_QUALITY_FULL:
                blended_rad = raw_steer_rad
            else:
                a = (quality - V_QUALITY_MIN) / (V_QUALITY_FULL - V_QUALITY_MIN)
                blended_rad = a * raw_steer_rad + (1-a) * self.v_last_valid_steer_rad

            self.v_dbg_blended_steer_rad = blended_rad
            self.v_last_valid_steer_rad  = blended_rad
            steer_hw = rad_to_hw(blended_rad)
            self.v_dbg_steer_hw   = steer_hw
            self.v_target_steer_hw = steer_hw
            self.v_target_speed    = self._vision_curvature_speed(center_pts)
            self.v_ctrl_mode       = 'LANE'
        else:
            recovery_rad = self._vision_recovery_steer()
            steer_hw     = rad_to_hw(recovery_rad)
            self.v_dbg_steer_hw          = steer_hw
            self.v_dbg_raw_steer_rad     = 0.0
            self.v_dbg_blended_steer_rad = recovery_rad
            self.v_target_steer_hw = steer_hw
            self.v_target_speed    = V_SPEED_CRAWL
            self.v_ctrl_mode       = 'RECOVERY'

        # 명령 저장
        self.vision_cmd.steering_angle = float(self.v_target_steer_hw)
        self.vision_cmd.speed          = float(self.v_target_speed)

        self.v_frame_count += 1
        self._vision_log_csv()
        self._vision_publish_vis(img, lane_raw, header)

    def _vision_kalman_tracking(self, lane_roi, lane_in_roi):
        h, w = self.v_img_h, self.v_img_w
        h_roi   = h - self.v_roi_y
        slice_h = max(1, h_roi // V_N_SLICES)

        img_center = w // 2 + V_CAR_CENTER_OFFSET_PX
        mid = int(round(max(
            img_center - V_ADAPTIVE_MID_MAX_OFFSET,
            min(img_center + V_ADAPTIVE_MID_MAX_OFFSET, self.v_adaptive_mid))))
        self.v_dbg_adaptive_mid = mid

        trusted_hw = int(np.median(self.v_half_w_buf))
        center_pts = []; left_pts_dbg = []; right_pts_dbg = []
        uncertainties = []; valid_slices = 0
        left_det = right_det = False
        lane_center_for_mid = None

        for s in range(V_N_SLICES):
            yl = self.v_roi_y + s * slice_h
            yh = min(self.v_roi_y + (s+1) * slice_h, h)
            cy = (yl + yh) // 2

            if s in self.v_kf:
                self.v_kf[s].predict()

            lx_meas = rx_meas = None
            lx_valid = rx_valid = False

            if lane_in_roi:
                slice_mask = lane_roi[yl:yh, :]
                _, xs = np.where(slice_mask > 0)
                if len(xs) > 0:
                    xs_left  = xs[xs <  mid]
                    xs_right = xs[xs >= mid]
                    if len(xs_left) >= V_MIN_PIXELS_PER_SIDE:
                        lx_meas = float(np.mean(xs_left)); lx_valid = True
                        left_det = True; left_pts_dbg.append((int(lx_meas), cy))
                    if len(xs_right) >= V_MIN_PIXELS_PER_SIDE:
                        rx_meas = float(np.mean(xs_right)); rx_valid = True
                        right_det = True; right_pts_dbg.append((int(rx_meas), cy))

            measured_center = None
            measure_noise = V_KF_R_CENTER

            if lx_valid and rx_valid:
                measured_center = (lx_meas + rx_meas) / 2.0
                hw_val = (rx_meas - lx_meas) / 2.0
                if V_HALF_W_MIN <= hw_val <= V_HALF_W_MAX:
                    self.v_half_w_buf.append(hw_val)
                    trusted_hw = int(np.median(self.v_half_w_buf))
                    self.v_dbg_half_w = trusted_hw
                measure_noise = V_KF_R_CENTER
            elif lx_valid:
                measured_center = lx_meas + trusted_hw
                measure_noise = V_KF_R_LEFT
            elif rx_valid:
                measured_center = rx_meas - trusted_hw
                measure_noise = V_KF_R_RIGHT

            if measured_center is not None:
                cx_clamped = max(0.0, min(float(w-1), measured_center))
                if s not in self.v_kf:
                    self.v_kf[s] = SliceKalmanFilter(cx_clamped)
                else:
                    self.v_kf[s].update(cx_clamped, measure_noise)

            if s in self.v_kf and self.v_kf[s].is_reliable():
                kf = self.v_kf[s]
                est_cx = max(0, min(w-1, int(round(kf.cx))))
                center_pts.append((est_cx, cy))
                uncertainties.append(kf.uncertainty)
                if measured_center is not None or kf.coasting_frames <= V_KF_MAX_COASTING // 2:
                    valid_slices += 1
                if s == 0:
                    lane_center_for_mid = float(est_cx)
            else:
                if s in self.v_kf:
                    del self.v_kf[s]

        if lane_center_for_mid is not None and left_det and right_det:
            self.v_adaptive_mid = (V_ADAPTIVE_MID_ALPHA * lane_center_for_mid
                                   + (1 - V_ADAPTIVE_MID_ALPHA) * self.v_adaptive_mid)
        elif lane_center_for_mid is not None:
            self.v_adaptive_mid = (V_ADAPTIVE_MID_ALPHA * 0.1 * lane_center_for_mid
                                   + (1 - V_ADAPTIVE_MID_ALPHA * 0.1) * self.v_adaptive_mid)

        self.v_dbg_lane_pts = center_pts
        self.v_dbg_left_pts = left_pts_dbg
        self.v_dbg_right_pts = right_pts_dbg
        self.v_dbg_kf_uncertainty = uncertainties
        quality = valid_slices / V_N_SLICES
        return center_pts, quality, left_det, right_det

    def _vision_pure_pursuit(self, center_pts) -> float:
        car_x = self.v_img_w // 2 + V_CAR_CENTER_OFFSET_PX
        car_y = self.v_img_h
        current_speed = max(self.v_target_speed, 0.05)
        ld_m = max(V_LOOKAHEAD_MIN, min(V_LOOKAHEAD_MAX, V_LOOKAHEAD_GAIN * current_speed))
        ld_px = ld_m * V_PIX_PER_M
        self.v_dbg_ld_m = ld_m

        target = None
        for pt in reversed(center_pts):
            if math.hypot(pt[0]-car_x, car_y-pt[1]) >= ld_px:
                target = pt; break
        if target is None:
            target = center_pts[0]
        self.v_dbg_lookahead = target

        dx_m = (target[0] - car_x) / V_PIX_PER_M
        dy_m = (car_y - target[1]) / V_PIX_PER_M
        ld = math.hypot(dx_m, dy_m)
        if ld < 0.01:
            self.v_dbg_alpha_deg = self.v_dbg_curv = 0.0; return 0.0

        alpha = math.atan2(-dx_m, dy_m)
        sin_a = math.sin(alpha)
        curvature = 2.0 * sin_a / ld if abs(sin_a) > 1e-6 else 0.0
        steer = math.atan(WHEELBASE * curvature)
        self.v_dbg_alpha_deg = math.degrees(alpha)
        self.v_dbg_curv = curvature
        return float(max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer)))

    def _vision_curvature_speed(self, center_pts) -> float:
        if len(center_pts) < 4: return V_SPEED_STRAIGHT
        total = 0.0
        for i in range(2, len(center_pts)):
            dx_c = center_pts[i][0]-center_pts[i-1][0]
            dy_c = center_pts[i][1]-center_pts[i-1][1]
            dx_p = center_pts[i-1][0]-center_pts[i-2][0]
            dy_p = center_pts[i-1][1]-center_pts[i-2][1]
            dh = math.atan2(dy_c, dx_c) - math.atan2(dy_p, dx_p)
            while dh >  math.pi: dh -= 2*math.pi
            while dh < -math.pi: dh += 2*math.pi
            total += abs(dh)
        if total >= math.radians(V_CURVE_THRESH_DEG):
            ratio = min(1.0, math.degrees(total) / (V_CURVE_THRESH_DEG * 3))
            slow = V_CURVE_SLOW_RATIO + (1 - V_CURVE_SLOW_RATIO) * (1 - ratio)
            return float(max(V_SPEED_CURVE_MIN, V_SPEED_STRAIGHT * slow))
        return V_SPEED_STRAIGHT

    def _vision_recovery_steer(self) -> float:
        lost = self.v_lane_sm.lost_side
        if lost == 'right': return  MAX_STEER_RAD * V_RECOVERY_STEER_RATIO
        if lost == 'left':  return -MAX_STEER_RAD * V_RECOVERY_STEER_RATIO
        return 0.0

    def _vision_check_emergency(self) -> bool:
        if self.latest_scan is None: return False
        r = np.array(self.latest_scan.ranges, dtype=np.float32)
        a = self.latest_scan.angle_min + np.arange(len(r)) * self.latest_scan.angle_increment
        return bool(((np.abs(a) < math.radians(V_EMG_FOV_DEG))
                     & (r > 0.01) & (r < V_EMG_DIST_M) & np.isfinite(r)).any())

    def _vision_log_csv(self):
        if self.v_csv_writer is None: return
        pts = self.v_dbg_lane_pts
        cx0, cy0 = pts[0] if len(pts) > 0 else (-1, -1)
        cx1, cy1 = pts[1] if len(pts) > 1 else (-1, -1)
        cx2, cy2 = pts[2] if len(pts) > 2 else (-1, -1)
        unc_avg = float(np.mean(self.v_dbg_kf_uncertainty)) if self.v_dbg_kf_uncertainty else 0.0
        self.v_csv_writer.writerow([
            self.v_frame_count, time.time(), self.v_ctrl_mode,
            self.v_lane_sm.state, self.v_lane_sm.lost_side or '',
            self.v_dbg_adaptive_mid, self.v_dbg_half_w,
            f'{self.v_dbg_quality:.3f}', len(self.v_dbg_lane_pts),
            cx0, cy0, cx1, cy1, cx2, cy2, f'{unc_avg:.1f}',
            f'{self.v_dbg_ld_m:.3f}', f'{self.v_dbg_alpha_deg:.2f}',
            f'{self.v_dbg_curv:.6f}',
            f'{math.degrees(self.v_dbg_raw_steer_rad):.2f}',
            f'{math.degrees(self.v_dbg_blended_steer_rad):.2f}',
            f'{self.v_dbg_steer_hw:.4f}', f'{self.v_target_speed:.3f}'])
        if self.v_frame_count % 10 == 0:
            self.v_csv_file.flush()

    def _vision_publish_vis(self, img, lane_roi, header):
        try:
            vis = img.copy()
            ol = np.zeros_like(vis); ol[lane_roi > 0] = [0, 220, 0]
            vis = cv2.addWeighted(vis, 0.7, ol, 0.3, 0)

            cv2.line(vis, (0, self.v_roi_y), (self.v_img_w, self.v_roi_y), (0, 200, 200), 1)
            img_center = self.v_img_w // 2 + V_CAR_CENTER_OFFSET_PX
            cv2.line(vis, (img_center, self.v_roi_y), (img_center, self.v_img_h), (60, 60, 60), 1)

            mid = self.v_dbg_adaptive_mid
            cv2.line(vis, (mid, self.v_roi_y), (mid, self.v_img_h), (0, 220, 255), 1)

            for pt in self.v_dbg_left_pts:
                cv2.circle(vis, pt, 4, (255, 80, 80), -1)
            for pt in self.v_dbg_right_pts:
                cv2.circle(vis, pt, 4, (80, 80, 255), -1)

            for i, (pt, unc) in enumerate(
                    zip(self.v_dbg_lane_pts, self.v_dbg_kf_uncertainty)):
                ratio = min(1.0, unc / (V_KF_P_INIT * 2))
                color = (0, int(255*(1-ratio)), int(255*ratio))
                cv2.circle(vis, pt, 6, color, -1)
                if i in self.v_kf and self.v_kf[i].coasting_frames > 0:
                    cv2.putText(vis, f"c{self.v_kf[i].coasting_frames}",
                                (pt[0]+7, pt[1]-3),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.3, (0, 165, 255), 1)

            car_x = self.v_img_w // 2 + V_CAR_CENTER_OFFSET_PX
            car_y = self.v_img_h
            cv2.drawMarker(vis, (car_x, car_y-5), (0, 0, 255),
                           cv2.MARKER_TRIANGLE_UP, 14, 2)
            if self.v_dbg_lookahead and self.v_ctrl_mode == 'LANE':
                lx, ly = self.v_dbg_lookahead
                cv2.line(vis, (car_x, car_y), (lx, ly), (255, 0, 255), 2)
                cv2.circle(vis, (lx, ly), 10, (255, 0, 255), 2)

            unc_avg = float(np.mean(self.v_dbg_kf_uncertainty)) \
                      if self.v_dbg_kf_uncertainty else 0.0
            coasting_n = sum(1 for kf in self.v_kf.values() if kf.coasting_frames > 0)
            mode_col = {'LANE': (100,255,100), 'RECOVERY': (255,200,50),
                        'EMERGENCY': (60,60,255)}.get(self.v_ctrl_mode, (200,200,200))
            hud = [
                (f"[{self.v_ctrl_mode}] spd:{self.v_target_speed:.2f} "
                 f"hw:{self.v_target_steer_hw:+.4f}", mode_col),
                (f"PP a:{self.v_dbg_alpha_deg:+.1f} "
                 f"ld:{self.v_dbg_ld_m:.2f}m k:{self.v_dbg_curv:.4f}", (255,255,255)),
                (f"Q:{self.v_dbg_quality:.2f} KF_unc:{unc_avg:.0f} "
                 f"coast:{coasting_n}/{V_N_SLICES}",
                 (0,200,100) if coasting_n == 0 else (0,165,255)),
            ]
            for i, (text, color) in enumerate(hud):
                cv2.putText(vis, text, (8, 22+i*22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.47, color, 1)

            out = self.v_bridge.cv2_to_imgmsg(vis, 'bgr8')
            out.header = header; self.pub_vis.publish(out)
        except Exception:
            pass

    def shutdown(self):
        try:
            publish_stop(self.pub_cmd, self.context)
        finally:
            if self.v_csv_file is not None:
                self.v_csv_file.close()


def main(args=None):
    run_controller(VisionNode, args)


if __name__ == '__main__':
    main()
