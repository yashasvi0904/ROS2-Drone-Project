"""
Finds the red vehicle in the downward camera image.

Subscribes  /down_camera/image_raw, /down_camera/camera_info, /odom
Publishes   /vehicle/detection (vision_msgs/Detection2D, pixels), only when the car is seen
            /vehicle/image (sensor_msgs/Image), the camera image with the result drawn in
"""

from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, ObjectHypothesisWithPose

from drone_autonomy.node_utils import declare_dataclass, run
from drone_autonomy.vision import DetectorConfig, draw_overlay, VehicleDetector

ROOF_HEIGHT = 0.6       # height of the car [m]


class VehicleDetectorNode(Node):
    """Wraps VehicleDetector in ROS topics."""

    def __init__(self):
        super().__init__('vehicle_detector')
        self.detector = VehicleDetector(declare_dataclass(self, DetectorConfig()))
        self.bridge = CvBridge()
        self.focal_length = None
        self.height = None
        self.status = ''

        self.detection_pub = self.create_publisher(Detection2D, 'vehicle/detection', 10)
        self.image_pub = self.create_publisher(Image, 'vehicle/image', 2)
        self.create_subscription(
            Image, 'down_camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, 'down_camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'follow_state', self.on_status, 10)

    def on_info(self, msg):
        self.focal_length = msg.k[0]

    def on_odom(self, msg):
        self.height = msg.pose.pose.position.z

    def on_status(self, msg):
        self.status = msg.data

    def on_image(self, msg):
        if self.focal_length is None or self.height is None:
            return
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        distance = self.height - ROOF_HEIGHT
        detection = None
        if distance > 1.0:      # too low to see the whole car
            detection, mask = self.detector.detect(image, self.focal_length / distance)
        else:
            mask = self.detector.color_mask(image)

        if detection is not None:
            out = Detection2D()
            out.header = msg.header
            # The angle of the long side, not the driving direction: it is ambiguous by 180 deg.
            out.bbox.center.position.x = detection.u
            out.bbox.center.position.y = detection.v
            out.bbox.center.theta = detection.angle
            out.bbox.size_x = detection.length
            out.bbox.size_y = detection.width
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = 'vehicle'
            result.hypothesis.score = detection.score
            out.results.append(result)
            self.detection_pub.publish(out)

        if self.image_pub.get_subscription_count() > 0:
            overlay = self.bridge.cv2_to_imgmsg(
                draw_overlay(image, detection, mask, self.status), 'bgr8')
            overlay.header = msg.header
            self.image_pub.publish(overlay)


def main():
    run(VehicleDetectorNode)
