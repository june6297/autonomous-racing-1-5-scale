"""u-blox GNSS 웨이포인트 추종 ROS 2 노드."""

import csv
import math
import os
from collections import deque
from datetime import datetime

import numpy as np
import pandas as pd
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist
from pyproj import Transformer
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float32, Int32
from ublox_msgs.msg import NavPVT

from .drive_common import (
    COMMAND_TOPIC, DRIVE_PERIOD, LOG_DIR, MAX_STEER_RAD,
    WHEELBASE, publish_stop, rad_to_hw, run_controller,
)

G_DRIVE_LOG     = str(LOG_DIR / 'drive.csv')
G_WP_LOG        = str(LOG_DIR / 'waypoints_used.csv')

G_LOOKAHEAD_GAIN = 4.0
G_LOOKAHEAD_MIN  = 1.0
G_LOOKAHEAD_MAX  = 2.5

G_TARGET_SPEED = 2.0
G_MIN_SPEED    = 2.0

G_CURVE_LOOKAHEAD_WP = 8
G_CURVE_THRESH_DEG   = 7.0
G_CURVE_SLOW_RATIO   = 1.0

G_WP_REACH_DIST  = 0.7
G_FINAL_STOP_DIST = 1.2
G_MIN_WP_SPACING  = 1.0

G_POS_MA_SIZE   = 3
G_POS_EMA_ALPHA = 0.4

G_TOPIC_GPS    = "/ublox_gps_node/fix"
G_TOPIC_NAVPVT = "/ublox_gps_node/navpvt"

G_UTM_ZONE = "52N"
G_HEADING_ACC_ERROR = 10.0
G_COL_LAT = "latitude"
G_COL_LON = "longitude"

_UTM_TRANSFORMER = Transformer.from_crs(
    "epsg:4326", f"epsg:326{G_UTM_ZONE[:-1]}", always_xy=True)


def normalize_angle(a):
    while a >  math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a


class GpsPositionFilter:
    def __init__(self, window_size=3, alpha=0.5):
        self._buf_x = deque(maxlen=window_size)
        self._buf_y = deque(maxlen=window_size)
        self._ema_x = self._ema_y = None
        self._alpha = alpha

    @property
    def ready(self):
        return len(self._buf_x) == self._buf_x.maxlen

    def update(self, x, y):
        self._buf_x.append(x); self._buf_y.append(y)
        ma_x = sum(self._buf_x) / len(self._buf_x)
        ma_y = sum(self._buf_y) / len(self._buf_y)
        if self._ema_x is None:
            self._ema_x, self._ema_y = ma_x, ma_y
        else:
            self._ema_x = self._alpha * ma_x + (1 - self._alpha) * self._ema_x
            self._ema_y = self._alpha * ma_y + (1 - self._alpha) * self._ema_y
        return self._ema_x, self._ema_y


class ForwardCurvatureEstimator:
    def __init__(self, waypoints, n_ahead=8, thresh_deg=7.0):
        self._wp = waypoints
        self._n = n_ahead
        self._thr = math.radians(thresh_deg)
        self._pre = self._precompute()

    def _precompute(self):
        n = len(self._wp); changes = [0.0] * n; headings = []
        for i in range(1, n):
            dx = self._wp[i][0] - self._wp[i-1][0]
            dy = self._wp[i][1] - self._wp[i-1][1]
            headings.append(math.atan2(dy, dx))
        for i in range(1, len(headings)):
            changes[i] = abs(normalize_angle(headings[i] - headings[i-1]))
        return changes

    def is_sharp_curve_ahead(self, wp_index):
        end = min(wp_index + self._n, len(self._wp))
        total = sum(self._pre[wp_index:end])
        return total >= self._thr, total


def _is_utm_value(val): return abs(val) > 1000.0

def gps_to_utm(lat, lon):
    return _UTM_TRANSFORMER.transform(lon, lat)

def _downsample_waypoints(waypoints, min_spacing):
    if min_spacing <= 0.0 or len(waypoints) == 0: return waypoints
    kept = [0]
    for i in range(1, len(waypoints)):
        x0, y0 = waypoints[kept[-1]]; x1, y1 = waypoints[i]
        d = math.hypot(x1-x0, y1-y0)
        if d >= min_spacing: kept.append(i)
    if kept[-1] != len(waypoints) - 1: kept.append(len(waypoints) - 1)
    return waypoints[kept]

def load_waypoints(filepath):
    ext = os.path.splitext(filepath)[1].lower()
    df = pd.read_csv(filepath) if ext == '.csv' else pd.read_excel(filepath)
    col_map = {c.strip().lower(): c for c in df.columns}
    lat_col = col_map.get(G_COL_LAT.lower()) or col_map.get('lat') or col_map.get('latitude')
    lon_col = col_map.get(G_COL_LON.lower()) or col_map.get('lon') or col_map.get('longitude')
    utm_x_col = (col_map.get('x 좌표 (m)') or col_map.get('x좌표(m)') or col_map.get('x')
                 or col_map.get('easting') or col_map.get('x 좌표') or col_map.get('x좌표'))
    utm_y_col = (col_map.get('y 좌표 (m)') or col_map.get('y좌표(m)') or col_map.get('y')
                 or col_map.get('northing') or col_map.get('y 좌표') or col_map.get('y좌표'))
    num_cols = [c for c in df.columns if pd.api.types.is_numeric_dtype(df[c])]
    first_row = df[num_cols].dropna().iloc[0]
    first_val = float(first_row.iloc[-2]) if len(first_row) >= 2 else float(first_row.iloc[0])

    if utm_x_col and utm_y_col and _is_utm_value(first_val):
        xs, ys = df[utm_x_col].astype(float).values, df[utm_y_col].astype(float).values
    elif lat_col and lon_col:
        lats = df[lat_col].astype(float).values; lons = df[lon_col].astype(float).values
        xs, ys = _UTM_TRANSFORMER.transform(lons, lats)
    else:
        if _is_utm_value(first_val):
            xs, ys = df[num_cols[-2]].astype(float).values, df[num_cols[-1]].astype(float).values
        else:
            lats = df[num_cols[-2]].astype(float).values; lons = df[num_cols[-1]].astype(float).values
            xs, ys = _UTM_TRANSFORMER.transform(lons, lats)
    waypoints = np.column_stack([xs, ys])

    if G_MIN_WP_SPACING > 0.0:
        before = len(waypoints)
        waypoints = _downsample_waypoints(waypoints, G_MIN_WP_SPACING)
        print(f"[WP] 다운샘플링: {before} → {len(waypoints)}개 ({G_MIN_WP_SPACING}m 간격)")
    return waypoints

def compute_total_path_length(waypoints):
    total = 0.0
    for i in range(1, len(waypoints)):
        x0, y0 = waypoints[i-1]; x1, y1 = waypoints[i]
        total += math.hypot(x1-x0, y1-y0)
    return total


class GpsNode(Node):
    def __init__(self):
        super().__init__('gps_driver')
        direction = self.declare_parameter(
            'direction', 'forward', ParameterDescriptor(read_only=True),
        ).value
        if direction not in ('forward', 'reverse'):
            raise ValueError("GPS direction must be 'forward' or 'reverse'")

        waypoint_file = self.declare_parameter(
            'waypoint_file', '', ParameterDescriptor(read_only=True),
        ).value
        if not waypoint_file:
            raise ValueError("Set the waypoint_file parameter to the route CSV for this run")

        self.pub_cmd = self.create_publisher(AckermannDrive, COMMAND_TOPIC, 10)
        self.gps_cmd = AckermannDrive()
        self._init_gps(waypoint_file, forward=direction == 'forward')
        self.create_timer(DRIVE_PERIOD, self._drive_timer)
        self.create_timer(0.1, self._gps_control_loop)

    def _drive_timer(self):
        self.pub_cmd.publish(self.gps_cmd)

    def _init_gps(self, waypoint_file: str, forward: bool):
        # 웨이포인트 로드
        try:
            waypoints = load_waypoints(waypoint_file)
            self.get_logger().info(f"GPS: 웨이포인트 {len(waypoints)}개 로드")
        except Exception as e:
            waypoints = np.empty((0, 2))
            self.get_logger().warn(f"GPS: 웨이포인트 로드 실패 - {e}")

        # GPS 상태
        self.g_waypoints   = waypoints if forward else waypoints[::-1].copy()
        self.g_direction   = "정방향" if forward else "역방향"
        self.g_wp_index    = 0
        self.g_finished    = False
        self.g_wp_synced   = False

        self.g_x = self.g_y = self.g_heading = None
        self.g_heading_ready  = False
        self.g_origin_x = self.g_origin_y = None
        self.g_current_num_sv = 0
        self.g_prev_x = self.g_prev_y = None
        self.g_estimated_speed = G_TARGET_SPEED

        self.g_pos_filter = GpsPositionFilter(G_POS_MA_SIZE, G_POS_EMA_ALPHA)
        self.g_curve_est  = None
        if len(self.g_waypoints) > 0:
            self.g_curve_est = ForwardCurvatureEstimator(
                self.g_waypoints, G_CURVE_LOOKAHEAD_WP, G_CURVE_THRESH_DEG)
            self.g_total_path = compute_total_path_length(self.g_waypoints)
            self.g_decel_wp   = max(5, len(self.g_waypoints) // 10)
            self.get_logger().info(
                f"GPS: {self.g_direction} 설정 | 경로 {self.g_total_path:.1f}m")

        self.g_drive_log   = []

        # 구독 & 발행
        self.sub_gps    = self.create_subscription(NavSatFix, G_TOPIC_GPS,    self._gps_fix_cb,    10)
        self.sub_navpvt = self.create_subscription(NavPVT,    G_TOPIC_NAVPVT, self._gps_navpvt_cb, 10)

        self.g_pub_cmd_vel = self.create_publisher(Twist,   '/cmd_vel',           10)
        self.g_pub_steer   = self.create_publisher(Float32, '/vp/steering_angle', 10)
        self.g_pub_wp_idx  = self.create_publisher(Int32,   '/vp/waypoint_index', 10)

    def _gps_fix_cb(self, msg: NavSatFix):
        if msg.status.status < 0:
            return

        raw_x, raw_y = gps_to_utm(msg.latitude, msg.longitude)

        if self.g_origin_x is None:
            self.g_origin_x, self.g_origin_y = raw_x, raw_y

        if not self.g_heading_ready:
            d = math.hypot(raw_x - self.g_origin_x, raw_y - self.g_origin_y)
            if d >= 0.2:
                self.g_heading_ready = True
                self.get_logger().info(f"GPS: 헤딩 확정 ({d:.2f}m 이동)")

        sx, sy = self.g_pos_filter.update(raw_x, raw_y)

        if self.g_prev_x is not None:
            raw_spd = math.hypot(sx - self.g_prev_x, sy - self.g_prev_y) / 0.1
            self.g_estimated_speed = 0.3 * raw_spd + 0.7 * self.g_estimated_speed
            self.g_estimated_speed = max(0.0, min(5.0, self.g_estimated_speed))

        self.g_prev_x, self.g_prev_y = sx, sy
        self.g_x, self.g_y = sx, sy

    def _gps_navpvt_cb(self, msg: NavPVT):
        self.g_current_num_sv = msg.num_sv
        if msg.fix_type < 2 or not self.g_heading_ready:
            return
        head_acc = msg.head_acc / 1e5
        if head_acc > G_HEADING_ACC_ERROR:
            self.get_logger().warn(f"GPS: 헤딩 불량 ({head_acc:.1f}°)", throttle_duration_sec=2.0)
        self.g_heading = normalize_angle(math.radians(90.0 - msg.heading / 1e5))

    def _gps_control_loop(self):
        if len(self.g_waypoints) == 0:
            return
        if self.g_x is None or self.g_heading is None:
            self.get_logger().info("GPS: GPS/헤딩 대기...", throttle_duration_sec=2.0)
            return

        if self.g_finished:
            self.gps_cmd.speed = 0.0
            self.gps_cmd.steering_angle = 0.0
            return

        if not self.g_wp_synced:
            self._gps_sync_nearest()
            self.g_wp_synced = True

        self._gps_update_wp_index()

        if self.g_finished:
            self.get_logger().info(f"GPS: ★ 완주! [{self.g_direction}]")
            self.gps_cmd.speed = 0.0
            self.gps_cmd.steering_angle = 0.0
            self._gps_save_logs()
            return

        steer_rad = self._gps_vector_pursuit_steering()
        steer_hw  = rad_to_hw(steer_rad)
        speed     = self._gps_compute_speed()

        # 명령 저장
        self.gps_cmd.speed = float(speed)
        self.gps_cmd.steering_angle = float(steer_hw)

        # 보조 토픽 발행
        s = Float32(); s.data = float(steer_hw); self.g_pub_steer.publish(s)
        i = Int32(); i.data = self.g_wp_index; self.g_pub_wp_idx.publish(i)

        # cmd_vel
        twist = Twist()
        twist.linear.x = float(speed)
        twist.angular.z = (float(speed * math.tan(steer_rad) / WHEELBASE)
                           if abs(steer_rad) > 1e-6 and abs(speed) > 1e-6 else 0.0)
        self.g_pub_cmd_vel.publish(twist)

        # 로그
        self.g_drive_log.append((
            datetime.now().isoformat(timespec='milliseconds'),
            self.g_x, self.g_y, math.degrees(self.g_heading),
            math.degrees(steer_rad), steer_hw, speed,
            self.g_current_num_sv, self.g_wp_index,
            self.g_estimated_speed, self.g_direction))

        if len(self.g_drive_log) % 100 == 0:
            self._gps_save_logs()

        is_curve, _ = self.g_curve_est.is_sharp_curve_ahead(self.g_wp_index)
        ld = max(G_LOOKAHEAD_MIN, min(G_LOOKAHEAD_MAX, G_LOOKAHEAD_GAIN * self.g_estimated_speed))
        tx, ty = self.g_waypoints[self.g_wp_index]
        dist_wp = math.hypot(self.g_x - tx, self.g_y - ty)

        self.get_logger().info(
            f"[GPS/{self.g_direction[0]}] idx={self.g_wp_index}/{len(self.g_waypoints)-1} "
            f"dist={dist_wp:.2f}m steer={math.degrees(steer_rad):+.1f}° "
            f"spd={speed:.3f}({'CURVE' if is_curve else 'LINE'}) "
            f"ld={ld:.2f}m",
            throttle_duration_sec=0.5)

    def _gps_vector_pursuit_steering(self) -> float:
        idx = self._gps_find_lookahead_index()
        lx, ly = self.g_waypoints[idx]
        dx, dy = lx - self.g_x, ly - self.g_y
        ld = math.hypot(dx, dy)
        if ld < 0.01:
            return 0.0

        lx_veh =  math.cos(self.g_heading) * dx + math.sin(self.g_heading) * dy
        ly_veh = -math.sin(self.g_heading) * dx + math.cos(self.g_heading) * dy
        alpha  = math.atan2(ly_veh, lx_veh)
        sin_a  = math.sin(alpha)
        curvature = (1.0 / (ld / (2.0 * sin_a)) if abs(sin_a) > 1e-6 else 0.0)
        steer = math.atan(WHEELBASE * curvature)
        return max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer))

    def _gps_find_lookahead_index(self) -> int:
        ld = max(G_LOOKAHEAD_MIN, min(G_LOOKAHEAD_MAX,
                                       G_LOOKAHEAD_GAIN * self.g_estimated_speed))
        n = len(self.g_waypoints)
        for i in range(self.g_wp_index, n):
            wx, wy = self.g_waypoints[i]
            if math.hypot(wx - self.g_x, wy - self.g_y) >= ld:
                return i
        return n - 1

    def _gps_compute_speed(self) -> float:
        remaining = len(self.g_waypoints) - self.g_wp_index
        if remaining <= self.g_decel_wp:
            ratio = remaining / self.g_decel_wp
            return max(G_MIN_SPEED, G_TARGET_SPEED * ratio)

        is_curve, curve_change = self.g_curve_est.is_sharp_curve_ahead(self.g_wp_index)
        if is_curve:
            curve_ratio = min(1.0, math.degrees(curve_change) / (G_CURVE_THRESH_DEG * 3))
            slow = G_CURVE_SLOW_RATIO + (1.0 - G_CURVE_SLOW_RATIO) * (1.0 - curve_ratio)
            return max(G_MIN_SPEED, G_TARGET_SPEED * slow)
        return G_TARGET_SPEED

    def _gps_sync_nearest(self):
        n = len(self.g_waypoints)
        min_d, nearest = float('inf'), 0
        for i in range(n):
            wx, wy = self.g_waypoints[i]
            d = math.hypot(wx - self.g_x, wy - self.g_y)
            if d < min_d:
                min_d, nearest = d, i
        self.g_wp_index = nearest
        self.get_logger().info(
            f"[GPS 동기화] WP[{nearest}] (거리={min_d:.2f}m) "
            f"방향={self.g_direction} 잔여={n-nearest}개")

    def _gps_update_wp_index(self):
        while self.g_wp_index < len(self.g_waypoints):
            tx, ty = self.g_waypoints[self.g_wp_index]
            d = math.hypot(self.g_x - tx, self.g_y - ty)
            if self.g_wp_index == len(self.g_waypoints) - 1:
                if d < G_FINAL_STOP_DIST:
                    self.g_finished = True
                break
            elif d < G_WP_REACH_DIST:
                self.g_wp_index += 1
            else:
                break

    def _gps_save_logs(self):
        if not self.g_drive_log:
            return
        os.makedirs(os.path.dirname(os.path.abspath(G_DRIVE_LOG)) or '.', exist_ok=True)
        with open(G_DRIVE_LOG, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['timestamp','x','y','heading_deg','steer_deg','steer_hw',
                        'speed','num_sv','wp_index','estimated_speed','direction'])
            w.writerows(self.g_drive_log)

        with open(G_WP_LOG, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['index','x','y','reached','direction'])
            for i, (wx, wy) in enumerate(self.g_waypoints):
                w.writerow([i, wx, wy, 1 if i < self.g_wp_index else 0, self.g_direction])

    def shutdown(self):
        try:
            publish_stop(self.pub_cmd, self.context)
        finally:
            self._gps_save_logs()


def main(args=None):
    run_controller(GpsNode, args)


if __name__ == '__main__':
    main()
