import argparse
import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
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


def rotation_matrix_to_quaternion(rotation):
    trace = rotation[0, 0] + rotation[1, 1] + rotation[2, 2]
    if trace > 0:
        scale = 0.5 / math.sqrt(trace + 1.0)
        return ((rotation[2, 1] - rotation[1, 2]) * scale,
                (rotation[0, 2] - rotation[2, 0]) * scale,
                (rotation[1, 0] - rotation[0, 1]) * scale,
                0.25 / scale)
    if rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = 2.0 * math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2])
        return (0.25 * scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
                (rotation[2, 1] - rotation[1, 2]) / scale)
    if rotation[1, 1] > rotation[2, 2]:
        scale = 2.0 * math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2])
        return ((rotation[0, 1] + rotation[1, 0]) / scale,
                0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale)
    scale = 2.0 * math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1])
    return ((rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
            0.25 * scale,
            (rotation[1, 0] - rotation[0, 1]) / scale)


class ArucoDetector:

    def __init__(self, dict_name='DICT_4X4_50', marker_size=0.05):
        self.marker_size = marker_size
        self.dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICTS[dict_name])
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.params = cv2.aruco.DetectorParameters_create()
            self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = None
        else:
            self.params = cv2.aruco.DetectorParameters()
            self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.params)

        half_size = marker_size / 2.0
        self.obj_points = np.array(
            [[-half_size, half_size, 0], [half_size, half_size, 0],
             [half_size, -half_size, 0], [-half_size, -half_size, 0]],
            dtype=np.float32,
        )
        self.K = np.array(
            [[600.0, 0, 320.0], [0, 600.0, 240.0], [0, 0, 1]],
            dtype=np.float64,
        )
        self.D = np.zeros(5, dtype=np.float64)

    def set_intrinsics(self, camera_matrix, distortion):
        self.K = np.array(camera_matrix, dtype=np.float64).reshape(3, 3)
        self.D = np.array(distortion, dtype=np.float64) if len(distortion) else np.zeros(5)

    def set_marker_size(self, marker_size):
        marker_size = float(marker_size)
        if marker_size <= 0:
            raise ValueError('marker_size must be greater than zero')
        self.marker_size = marker_size
        half_size = marker_size / 2.0
        self.obj_points = np.array(
            [[-half_size, half_size, 0], [half_size, half_size, 0],
             [half_size, -half_size, 0], [-half_size, -half_size, 0]],
            dtype=np.float32,
        )

    def process(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.params
            )
        markers = []
        if ids is None:
            return markers

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for corner, marker_id in zip(corners, ids.flatten()):
            points = corner.reshape(4, 2).astype(np.float32)
            success, rotation_vector, translation_vector = cv2.solvePnP(
                self.obj_points,
                points,
                self.K,
                self.D,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if not success:
                continue
            cv2.drawFrameAxes(
                frame, self.K, self.D, rotation_vector, translation_vector,
                self.marker_size * 0.5,
            )

            x, y, z = (float(value) for value in translation_vector.flatten())
            qx, qy, qz, qw = rotation_matrix_to_quaternion(
                cv2.Rodrigues(rotation_vector)[0]
            )
            center = points.mean(axis=0)

            marker = ArucoMarker()
            marker.id = int(marker_id)
            marker.pixel_x = float(center[0])
            marker.pixel_y = float(center[1])
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z
            marker.pose.orientation.x = float(qx)
            marker.pose.orientation.y = float(qy)
            marker.pose.orientation.z = float(qz)
            marker.pose.orientation.w = float(qw)
            marker.distance = float(math.sqrt(x * x + y * y + z * z))
            markers.append(marker)

            label_position = points[0].astype(int)
            cv2.putText(
                frame,
                f'id:{marker.id} {marker.distance:.2f}m',
                (label_position[0], label_position[1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )
        return markers


class ArucoPublisher(Node):

    def __init__(self, args):
        super().__init__('aruco_detect')
        self.args = args
        self.declare_parameter('marker_size', float(args.size))
        marker_size = float(self.get_parameter('marker_size').value)
        self.detector = ArucoDetector(args.dict, marker_size)
        self.add_on_set_parameters_callback(self.marker_size_parameter_callback)
        self.bridge = CvBridge()
        self.quit = False
        self.got_info = False
        self.got_image = False
        self.cap = None

        self.pub = self.create_publisher(ArucoMarkerArray, '/aruco/markers', 10)

        if args.webcam is not None:
            self.cap = cv2.VideoCapture(args.webcam)
            if not self.cap.isOpened():
                raise RuntimeError(f'Could not open webcam {args.webcam}')
            self.create_timer(1.0 / 30.0, self.webcam_tick)
            self.get_logger().info(f'Reading webcam {args.webcam} with default intrinsics')
        else:
            self.create_subscription(Image, args.image_topic, self.image_cb,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, args.info_topic, self.info_cb,
                                     qos_profile_sensor_data)
            self.create_timer(3.0, self.check_topics)
            self.get_logger().info(
                f'Subscribed to {args.image_topic} and {args.info_topic}'
            )

        self.get_logger().info(
            f'Publishing aruco_interfaces/msg/ArucoMarkerArray on /aruco/markers '
            f'(ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0 (default)")})'
        )

    def info_cb(self, msg):
        if self.got_info:
            return
        self.detector.set_intrinsics(msg.k, msg.d)
        self.got_info = True
        self.get_logger().info(
            f'Camera info: {msg.width}x{msg.height}, '
            f'K={np.round(self.detector.K, 1).tolist()}'
        )

    def image_cb(self, msg):
        if not self.got_image:
            self.got_image = True
            self.get_logger().info(
                f'First image: {msg.width}x{msg.height} {msg.encoding}'
            )
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as error:
            self.get_logger().error(f'cv_bridge error: {error}')
            return
        self.handle_frame(frame, msg.header.stamp, msg.header.frame_id or 'camera_link')

    def check_topics(self):
        if not self.got_image:
            image_topics = [
                name for name, types in self.get_topic_names_and_types()
                if 'sensor_msgs/msg/Image' in types
            ]
            self.get_logger().warning(
                f'No images on {self.args.image_topic}; available image topics: '
                f'{image_topics or "none"}'
            )

    def webcam_tick(self):
        success, frame = self.cap.read()
        if success:
            self.handle_frame(frame, self.get_clock().now().to_msg(), 'camera_link')

    def handle_frame(self, frame, stamp, frame_id):
        markers = self.detector.process(frame)
        output = ArucoMarkerArray()
        output.header.stamp = stamp
        output.header.frame_id = frame_id
        output.markers = markers
        self.pub.publish(output)

        for marker in markers:
            position = marker.pose.position
            self.get_logger().info(
                f'id={marker.id} pixel=({marker.pixel_x:.1f},{marker.pixel_y:.1f}) '
                f'xyz=({position.x:+.3f},{position.y:+.3f},{position.z:+.3f}) '
                f'distance={marker.distance:.3f} m'
            )

        if not self.args.no_window:
            cv2.imshow('ArUco', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.quit = True

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()

    def marker_size_parameter_callback(self, params):
        from rcl_interfaces.msg import SetParametersResult

        for param in params:
            if param.name != 'marker_size':
                continue
            marker_size = float(param.value)
            if marker_size <= 0:
                return SetParametersResult(
                    successful=False,
                    reason='marker_size must be greater than zero',
                )
            self.detector.set_marker_size(marker_size)
            self.get_logger().info(
                f'Updated marker_size to {marker_size:.3f} m'
            )
        return SetParametersResult(successful=True)


def main(args=None):
    parser = argparse.ArgumentParser(
        description='ArUco detector publishing aruco_interfaces messages'
    )
    parser.add_argument('--image-topic', default='/camera/rgb/image_raw')
    parser.add_argument('--info-topic', default='/camera/rgb/camera_info')
    parser.add_argument('--dict', default='DICT_4X4_50', choices=list(ARUCO_DICTS))
    parser.add_argument('--size', type=float, default=0.05,
                        help='marker black-square size in metres')
    parser.add_argument('--webcam', type=int, default=None,
                        help='read this webcam index directly')
    parser.add_argument('--no-window', action='store_true',
                        help='do not open the OpenCV window')
    app_args = remove_ros_args(args=args)
    if args is None:
        app_args = app_args[1:]
    parsed_args = parser.parse_args(args=app_args)

    rclpy.init(args=args)
    node = ArucoPublisher(parsed_args)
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
