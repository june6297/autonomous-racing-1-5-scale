"""LiDAR Follow-the-Gap 장애물 회피 ROS 2 노드."""

import math

import numpy as np
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker

from .drive_common import COMMAND_TOPIC, DRIVE_PERIOD, publish_stop, run_controller

F_MAX_LIDAR_DIST = 5.0
F_FOV_DEG        = 60.0
F_THRESHOLD      = 2.7
F_SMOOTHING_SIZE = 1
F_SAFETY_RADIUS  = 0.5
F_SPEED_NORMAL   = 0.15
F_SPEED_EVADE    = 0.1
F_STEER_GAIN     = 1.5
F_STEER_MAX      = 0.52


class FgmNode(Node):
    def __init__(self):
        super().__init__('fgm_driver')
        self.pub_cmd = self.create_publisher(AckermannDrive, COMMAND_TOPIC, 10)
        self.fgm_cmd = AckermannDrive()
        self._init_fgm()
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self._fgm_process_scan, 10)
        self.create_timer(DRIVE_PERIOD, self._drive_timer)

    def _drive_timer(self):
        self.pub_cmd.publish(self.fgm_cmd)

    def _init_fgm(self):
        self.f_fov_rad = math.radians(F_FOV_DEG)
        self.f_front_offset = 0.0
        self.f_initialized = False
        self.f_angles = None
        self.f_start_idx = 0
        self.f_end_idx = 0

        # FGM 시각화 퍼블리셔
        self.f_pub_fov    = self.create_publisher(Marker, '/fgm/fov_marker', 10)
        self.f_pub_gap    = self.create_publisher(Marker, '/fgm/gap_marker', 10)
        self.f_pub_steer  = self.create_publisher(Marker, '/fgm/steer_marker', 10)
        self.f_pub_safety = self.create_publisher(Marker, '/fgm/safety_zone', 10)
        self.f_pub_scan   = self.create_publisher(LaserScan, '/fgm/scan_fov', 10)

    def _fgm_process_scan(self, scan_msg):
        raw = np.array(scan_msg.ranges)
        if raw.size == 0:
            return

        if not self.f_initialized:
            angle_min = scan_msg.angle_min
            d_ang = scan_msg.angle_increment
            self.f_angles = angle_min + np.arange(raw.size) * d_ang
            low  = self.f_front_offset - self.f_fov_rad
            high = self.f_front_offset + self.f_fov_rad
            self.f_start_idx = int(round((low - angle_min) / d_ang)) % raw.size
            self.f_end_idx   = int(round((high - angle_min) / d_ang)) % raw.size
            self.f_initialized = True

        frame_id = scan_msg.header.frame_id

        # FOV & 안전 영역 시각화
        self._fgm_pub_fov_marker(frame_id)
        self._fgm_pub_safety_marker(frame_id)

        # FOV 추출
        if self.f_start_idx <= self.f_end_idx:
            proc = raw[self.f_start_idx:self.f_end_idx+1]
            fov_angles = self.f_angles[self.f_start_idx:self.f_end_idx+1]
        else:
            proc = np.concatenate((raw[self.f_start_idx:], raw[:self.f_end_idx+1]))
            fov_angles = np.concatenate((self.f_angles[self.f_start_idx:],
                                         self.f_angles[:self.f_end_idx+1]))

        proc = np.convolve(proc, np.ones(F_SMOOTHING_SIZE)/F_SMOOTHING_SIZE, 'same')
        proc = np.clip(proc, 0.0, F_MAX_LIDAR_DIST)

        # FOV 스캔 퍼블리시
        fov_scan = LaserScan()
        fov_scan.header = scan_msg.header
        fov_scan.angle_min = fov_angles[0]
        fov_scan.angle_max = fov_angles[-1]
        fov_scan.angle_increment = scan_msg.angle_increment
        fov_scan.range_min = scan_msg.range_min
        fov_scan.range_max = scan_msg.range_max
        fov_scan.ranges = proc.tolist()
        self.f_pub_scan.publish(fov_scan)

        # 1) 안전 영역 체크
        close_idxs = np.where(proc < F_SAFETY_RADIUS)[0]
        if close_idxs.size > 0:
            nearest = close_idxs[np.argmin(proc[close_idxs])]
            evade_angle = fov_angles[nearest]
            steer = max(min(evade_angle, F_STEER_MAX), -F_STEER_MAX)
            self._fgm_pub_steer_marker(frame_id, steer)
            self.fgm_cmd.steering_angle = float(steer)
            self.fgm_cmd.speed = float(F_SPEED_EVADE)
            self.get_logger().info(f"[FGM Safety] steer: {steer:.2f}", throttle_duration_sec=0.5)
            return

        # 2) Gap 탐색
        free = proc >= F_THRESHOLD
        max_len = 0; best_s = best_e = None; curr = None
        for i, ok in enumerate(free):
            if ok and curr is None:
                curr = i
            elif not ok and curr is not None:
                length = i - curr
                if length > max_len:
                    max_len, best_s, best_e = length, curr, i-1
                curr = None
        if curr is not None:
            length = len(proc) - curr
            if length > max_len:
                best_s, best_e = curr, len(proc)-1

        if best_s is not None:
            sa = fov_angles[best_s]; ea = fov_angles[best_e]
            self._fgm_pub_gap_marker(frame_id, sa, ea)
            mid_angle = (sa + ea) / 2.0
            self._fgm_pub_steer_marker(frame_id, mid_angle)
            idx = best_s + (best_e - best_s) // 2
            mid_idx = len(proc) / 2.0
            lidar_ang = (idx - mid_idx) * scan_msg.angle_increment
            steering_command = lidar_ang * F_STEER_GAIN
            self.fgm_cmd.steering_angle = float(max(min(steering_command, F_STEER_MAX), -F_STEER_MAX))
            self.get_logger().info(
                f"[FGM Gap] steer: {self.fgm_cmd.steering_angle:.2f}",
                throttle_duration_sec=0.5)

        self.fgm_cmd.speed = float(F_SPEED_NORMAL)

    def _fgm_pub_fov_marker(self, frame_id):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'fgm_fov'; m.id = 0; m.type = Marker.LINE_LIST; m.action = Marker.ADD
        m.scale.x = 0.02; m.color.g = 1.0; m.color.a = 1.0
        origin = Point()
        for angle in (self.f_front_offset - self.f_fov_rad,
                      self.f_front_offset + self.f_fov_rad):
            p = Point(); p.x = math.cos(angle)*F_MAX_LIDAR_DIST
            p.y = math.sin(angle)*F_MAX_LIDAR_DIST
            m.points.extend([origin, p])
        self.f_pub_fov.publish(m)

    def _fgm_pub_safety_marker(self, frame_id):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'fgm_safety'; m.id = 3; m.type = Marker.LINE_STRIP; m.action = Marker.ADD
        m.scale.x = 0.01; m.color.r = 1.0; m.color.g = 1.0; m.color.a = 0.5
        start_ang = self.f_front_offset - self.f_fov_rad
        end_ang   = self.f_front_offset + self.f_fov_rad
        for i in range(37):
            theta = start_ang + (end_ang - start_ang) * i / 36
            p = Point(); p.x = math.cos(theta)*F_SAFETY_RADIUS
            p.y = math.sin(theta)*F_SAFETY_RADIUS
            m.points.append(p)
        self.f_pub_safety.publish(m)

    def _fgm_pub_gap_marker(self, frame_id, sa, ea):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'fgm_gap'; m.id = 1; m.type = Marker.LINE_LIST; m.action = Marker.ADD
        m.scale.x = 0.02; m.color.r = 1.0; m.color.a = 1.0
        origin = Point()
        p1 = Point(); p1.x = math.cos(sa)*F_MAX_LIDAR_DIST; p1.y = math.sin(sa)*F_MAX_LIDAR_DIST
        p2 = Point(); p2.x = math.cos(ea)*F_MAX_LIDAR_DIST; p2.y = math.sin(ea)*F_MAX_LIDAR_DIST
        m.points.extend([origin, p1, origin, p2])
        self.f_pub_gap.publish(m)

    def _fgm_pub_steer_marker(self, frame_id, angle, length=2.0):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'fgm_steer'; m.id = 2; m.type = Marker.ARROW; m.action = Marker.ADD
        m.scale.x = 0.05; m.scale.y = 0.1; m.scale.z = 0.1
        m.color.b = 1.0; m.color.a = 1.0
        start = Point()
        end = Point(); end.x = math.cos(angle)*length; end.y = math.sin(angle)*length
        m.points = [start, end]
        self.f_pub_steer.publish(m)

    def shutdown(self):
        publish_stop(self.pub_cmd, self.context)


def main(args=None):
    run_controller(FgmNode, args)


if __name__ == '__main__':
    main()
