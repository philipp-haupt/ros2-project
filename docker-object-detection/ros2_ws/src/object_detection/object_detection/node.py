import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Pose, PoseArray
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import TransformStamped

from object_detection.vision import (
    build_color_masks,
    camera_to_world,
    component_centers,
    inside_sorting_workspace,
    pixel_to_camera,
    valid_depth_median,
)


class ObjectDetectionNode(Node):
    def __init__(self):
        super().__init__("object_detection_node")
        self.declare_parameter("min_component_area", 80)
        self.declare_parameter("min_saturation", 70)
        self.declare_parameter("min_value", 35)
        self.declare_parameter("sync_slop_seconds", 0.1)
        self.declare_parameter("workspace_x_min_meters", -0.28)
        self.declare_parameter("workspace_x_max_meters", 0.28)
        self.declare_parameter("workspace_z_min_meters", 0.005)
        self.declare_parameter("workspace_z_max_meters", 0.15)

        self._bridge = CvBridge()
        self._camera_info = None
        self._extrinsics = None
        self._warned_missing_calibration = False

        self._red_publisher = self.create_publisher(
            PoseArray, "/detect_red_object", 10
        )
        self._blue_publisher = self.create_publisher(
            PoseArray, "/detect_blue_object", 10
        )
        self.create_subscription(
            CameraInfo, "/mj/camera/camera_info", self._camera_info_callback, 10
        )
        self.create_subscription(
            TransformStamped,
            "/mj/camera/extrinsics",
            self._extrinsics_callback,
            10,
        )

        rgb_subscriber = Subscriber(
            self, Image, "/mj/camera/rgb", qos_profile=qos_profile_sensor_data
        )
        depth_subscriber = Subscriber(
            self, Image, "/mj/camera/depth", qos_profile=qos_profile_sensor_data
        )
        self._synchronizer = ApproximateTimeSynchronizer(
            [rgb_subscriber, depth_subscriber],
            queue_size=5,
            slop=float(self.get_parameter("sync_slop_seconds").value),
        )
        self._synchronizer.registerCallback(self._image_callback)
        self.get_logger().info("RGB-D color detection is ready")

    def _camera_info_callback(self, message):
        self._camera_info = message

    def _extrinsics_callback(self, message):
        self._extrinsics = message.transform

    def _image_callback(self, rgb_message, depth_message):
        if self._camera_info is None or self._extrinsics is None:
            if not self._warned_missing_calibration:
                self.get_logger().warning(
                    "Waiting for camera_info and camera extrinsics"
                )
                self._warned_missing_calibration = True
            return

        try:
            rgb_image = self._bridge.imgmsg_to_cv2(
                rgb_message, desired_encoding="rgb8"
            )
            depth_image = self._bridge.imgmsg_to_cv2(
                depth_message, desired_encoding="32FC1"
            )
        except CvBridgeError as error:
            self.get_logger().error(f"Could not convert camera image: {error}")
            return

        if rgb_image.shape[:2] != depth_image.shape[:2]:
            self.get_logger().error(
                "RGB and depth image dimensions do not match; skipping frame"
            )
            return

        red_mask, blue_mask = build_color_masks(
            rgb_image,
            min_saturation=int(self.get_parameter("min_saturation").value),
            min_value=int(self.get_parameter("min_value").value),
        )
        self._publish_detections(
            red_mask,
            depth_image,
            rgb_message,
            self._red_publisher,
        )
        self._publish_detections(
            blue_mask,
            depth_image,
            rgb_message,
            self._blue_publisher,
        )

    def _publish_detections(self, mask, depth_image, image_message, publisher):
        message = PoseArray()
        message.header.stamp = image_message.header.stamp
        message.header.frame_id = "world"
        min_area = int(self.get_parameter("min_component_area").value)

        transform = self._extrinsics
        translation = (
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        )
        rotation = (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        )

        for u, v, component in component_centers(mask, min_area=min_area):
            depth = valid_depth_median(depth_image[component])
            if depth is None:
                continue
            point_camera = pixel_to_camera(
                u, v, depth, self._camera_info.k
            )
            point_world = camera_to_world(point_camera, translation, rotation)
            if not inside_sorting_workspace(
                float(point_world[0]),
                float(point_world[2]),
                float(self.get_parameter("workspace_x_min_meters").value),
                float(self.get_parameter("workspace_x_max_meters").value),
                float(self.get_parameter("workspace_z_min_meters").value),
                float(self.get_parameter("workspace_z_max_meters").value),
            ):
                continue
            pose = Pose()
            pose.position.x = float(point_world[0])
            pose.position.y = float(point_world[1])
            pose.position.z = float(point_world[2])
            pose.orientation.w = 1.0
            message.poses.append(pose)

        publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
