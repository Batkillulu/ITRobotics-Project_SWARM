#!/usr/bin/env python3
"""
Standalone ArUco detector that publishes custom messages (aruco_interfaces/ArucoMarkerArray).

Run (after building aruco_interfaces):
    source /opt/ros/humble/setup.bash
    source ~/arucows/install/setup.bash
    export ROS_DOMAIN_ID=5                      # optional, same number on every machine
    python3 aruco_detect.py                     # image from ROS topic /image_raw
    python3 aruco_detect.py --webcam 0          # image straight from webcam, still publishes to ROS

Publishes:
    /aruco/markers   aruco_interfaces/msg/ArucoMarkerArray
"""

import argparse
import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from aruco_interfaces.msg import ArucoMarker, ArucoMarkerArray

ARUCO_DICTS = {
    'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
    'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
    'DICT_4X4_250': cv2.aruco.DICT_4X4_250,
    'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
    'DICT_5X5_100': cv2.aruco.DICT_5X5_100,
    'DICT_5X5_250': cv2.aruco.DICT_5X5_250,
    'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
    'DICT_6X6_250': cv2.aruco.DICT_6X6_250,
    'DICT_7X7_50': cv2.aruco.DICT_7X7_50,
    'DICT_ARUCO_ORIGINAL': cv2.aruco.DICT_ARUCO_ORIGINAL,
}


def rotation_matrix_to_quaternion(r):
    """3x3 rotation matrix -> quaternion (x, y, z, w)."""
    trace = r[0, 0] + r[1, 1] + r[2, 2]
    if trace > 0:
        s = 0.5 / math.sqrt(trace + 1.0)
        return ((r[2, 1] - r[1, 2]) * s, (r[0, 2] - r[2, 0]) * s,
                (r[1, 0] - r[0, 1]) * s, 0.25 / s)
    if r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        return (0.25 * s, (r[0, 1] + r[1, 0]) / s,
                (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s)
    if r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        return ((r[0, 1] + r[1, 0]) / s, 0.25 * s,
                (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s)
    s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
    return ((r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s,
            0.25 * s, (r[1, 0] - r[0, 1]) / s)


# =====================================================================
#  OpenCV detection
# =====================================================================
class ArucoDetector:

    def __init__(self, dict_name='DICT_4X4_50', marker_size=0.05):
        self.marker_size = marker_size
        self.dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICTS[dict_name])
        if hasattr(cv2.aruco, 'DetectorParameters_create'):      # OpenCV < 4.7
            self.params = cv2.aruco.DetectorParameters_create()
            self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = None
        else:                                                    # OpenCV >= 4.7
            self.params = cv2.aruco.DetectorParameters()
            self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.params)

        h = marker_size / 2.0
        self.obj_points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]],
                                   dtype=np.float32)
        self.K = np.array([[600.0, 0, 320.0], [0, 600.0, 240.0], [0, 0, 1]], dtype=np.float64)
        self.D = np.zeros(5, dtype=np.float64)

    def set_intrinsics(self, K, D):
        self.K = np.array(K, dtype=np.float64).reshape(3, 3)
        self.D = np.array(D, dtype=np.float64) if len(D) else np.zeros(5)

    def process(self, frame):
        """Detect markers and draw them. Returns a list of ArucoMarker messages."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary,
                                                      parameters=self.params)
        markers = []
        if ids is None:
            return markers

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for c, marker_id in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2).astype(np.float32)
            ok, rvec, tvec = cv2.solvePnP(self.obj_points, pts, self.K, self.D,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            cv2.drawFrameAxes(frame, self.K, self.D, rvec, tvec, self.marker_size * 0.5)

            x, y, z = (float(v) for v in tvec.flatten())
            qx, qy, qz, qw = rotation_matrix_to_quaternion(cv2.Rodrigues(rvec)[0])
            centre = pts.mean(axis=0)

            m = ArucoMarker()
            m.id = int(marker_id)
            m.pixel_x = float(centre[0])
            m.pixel_y = float(centre[1])
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.x, m.pose.orientation.y = float(qx), float(qy)
            m.pose.orientation.z, m.pose.orientation.w = float(qz), float(qw)
            m.distance = float(math.sqrt(x * x + y * y + z * z))
            markers.append(m)

            p = pts[0].astype(int)
            cv2.putText(frame, f'id:{m.id} {m.distance:.2f}m', (p[0], p[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return markers


# =====================================================================
#  ROS node
# =====================================================================
class ArucoPublisher(Node):

    def __init__(self, args):
        super().__init__('aruco_detect')
        self.args = args
        self.detector = ArucoDetector(args.dict, args.size)
        self.bridge = CvBridge()
        self.quit = False
        self.got_info = False
        self.got_image = False

        self.pub = self.create_publisher(ArucoMarkerArray, '/aruco/markers', 10)

        if args.webcam is not None:
            # Read webcam directly with OpenCV
            self.cap = cv2.VideoCapture(args.webcam)
            if not self.cap.isOpened():
                raise RuntimeError(f'Could not open webcam {args.webcam}')
            self.create_timer(1.0 / 30.0, self.webcam_tick)
            print(f'[aruco] Reading webcam {args.webcam} (default intrinsics)')
        else:
            # Subscribe to a ROS camera
            self.cap = None
            self.create_subscription(Image, args.image_topic, self.image_cb,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, args.info_topic, self.info_cb,
                                     qos_profile_sensor_data)
            self.create_timer(3.0, self.check_topics)
            print(f'[aruco] Subscribed to {args.image_topic} and {args.info_topic}')

        print(f'[aruco] Publishing on /aruco/markers  (ROS_DOMAIN_ID={self.domain_id()})')

    @staticmethod
    def domain_id():
        return os.environ.get('ROS_DOMAIN_ID', '0 (default)')

    # ---------- ROS camera input ----------
    def info_cb(self, msg):
        if self.got_info:
            return
        self.detector.set_intrinsics(msg.k, msg.d)
        self.got_info = True
        print(f'[aruco] Camera info: {msg.width}x{msg.height}, '
              f'K = {np.round(self.detector.K, 1).tolist()}')

    def image_cb(self, msg):
        if not self.got_image:
            self.got_image = True
            print(f'[aruco] First image: {msg.width}x{msg.height} {msg.encoding}')
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            print(f'[aruco] cv_bridge error: {e}')
            return
        self.handle_frame(frame, msg.header.stamp, msg.header.frame_id or 'camera_link')

    def check_topics(self):
        if not self.got_image:
            topics = [n for n, t in self.get_topic_names_and_types()
                      if 'sensor_msgs/msg/Image' in t]
            print(f'[aruco] No images on {self.args.image_topic} yet. '
                  f'Image topics: {topics or "none - is a camera node running?"}')

    # ---------- Webcam input ----------
    def webcam_tick(self):
        ok, frame = self.cap.read()
        if ok:
            self.handle_frame(frame, self.get_clock().now().to_msg(), 'camera_link')

    # ---------- Common ----------
    def handle_frame(self, frame, stamp, frame_id):
        markers = self.detector.process(frame)

        out = ArucoMarkerArray()
        out.header.stamp = stamp
        out.header.frame_id = frame_id
        out.markers = markers
        self.pub.publish(out)

        for m in markers:
            p = m.pose.position
            print(f'  id={m.id:3d}  px=({m.pixel_x:6.1f},{m.pixel_y:6.1f})  '
                  f'xyz=({p.x:+.3f},{p.y:+.3f},{p.z:+.3f})  dist={m.distance:.3f} m')

        if not self.args.no_window:
            cv2.imshow('ArUco', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.quit = True

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    p = argparse.ArgumentParser(description='ArUco detector publishing aruco_interfaces messages')
    p.add_argument('--image-topic', default='/image_raw')
    p.add_argument('--info-topic', default='/camera_info')
    p.add_argument('--dict', default='DICT_4X4_50', choices=list(ARUCO_DICTS))
    p.add_argument('--size', type=float, default=0.05, help='marker black-square size in metres')
    p.add_argument('--webcam', type=int, default=None, help='read this webcam index directly')
    p.add_argument('--no-window', action='store_true', help='do not open the OpenCV window')
    args = p.parse_args()

    rclpy.init()
    node = ArucoPublisher(args)
    try:
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
