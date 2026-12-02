import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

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
        super().__init__("object_detection")

        # Anpassbare Erkennungs- und Arbeitszellenparameter (Werte entsprechen 06_projekt.pdf)
        self.declare_parameter("min_component_area", 80)
        self.declare_parameter("min_saturation", 70)
        self.declare_parameter("min_value", 35)
        self.declare_parameter("sync_slop_seconds", 0.1)
        self.declare_parameter("workspace_x_min_meters", -0.25)
        self.declare_parameter("workspace_x_max_meters", 0.25)
        self.declare_parameter("workspace_y_min_meters", 0.20)
        self.declare_parameter("workspace_y_max_meters", 0.80)
        self.declare_parameter("workspace_z_min_meters", 0.005)
        self.declare_parameter("workspace_z_max_meters", 0.15)

        self._bridge = CvBridge()
        self._camera_info = None
        self._extrinsics = None
        self._warned_missing_calibration = False

        # Erkannte Objektpositionen je Farbe separat als PoseArray im „world“-Koordinatensystem veröffentlichen
        self._red_publisher = self.create_publisher(
            PoseArray, "/detect_red_object", 10
        )
        self._blue_publisher = self.create_publisher(
            PoseArray, "/detect_blue_object", 10
        )
        # Optionales Debug-Bild mit Begrenzungsrahmen für rqt_image_view
        self._debug_publisher = self.create_publisher(
            Image, "/object_detection/debug_image", 10
        )

        # Intrinsische und extrinsische Kameraparameter werden benötigt, um 2D-Pixel + Tiefe in 3D-„world“-Koordinaten umzurechnen
        self.create_subscription(
            CameraInfo, "/mj/camera/camera_info", self._camera_info_callback, 10
        )
        self.create_subscription(
            TransformStamped,
            "/mj/camera/extrinsics",
            self._extrinsics_callback,
            10,
        )

        # Kameradaten verwenden Sensor-Data-QoS (Best Effort) und kommen über zwei separate Topics an.
        # ApproximateTimeSynchronizer ordnet passende RGB- und Tiefenbilder innerhalb von sync_slop_seconds einander zu.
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
        self.get_logger().info(
            "Ready to detect red and blue objects from '/mj/camera'"
        )

    def _camera_info_callback(self, message):
        self._camera_info = message

    def _extrinsics_callback(self, message):
        self._extrinsics = message.transform

    def _image_callback(self, rgb_message, depth_message):
        # Warten, bis intrinsische und extrinsische Kameraparameter mindestens einmal empfangen wurden
        if self._camera_info is None or self._extrinsics is None:
            if not self._warned_missing_calibration:
                self.get_logger().warning(
                    "Waiting for camera_info and camera extrinsics"
                )
                self._warned_missing_calibration = True
            return

        # ROS-Image-Nachrichten in NumPy-Arrays umwandeln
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

        # Rote und blaue Pixel im HSV-Farbraum segmentieren
        red_mask, blue_mask = build_color_masks(
            rgb_image,
            min_saturation=int(self.get_parameter("min_saturation").value),
            min_value=int(self.get_parameter("min_value").value),
        )

        # Erkannte Objekte in eine Kopie des Debug-Bildes einzeichnen (nützlich in rqt_image_view)
        debug_image = rgb_image.copy()

        self._detect_and_publish(
            color_name="red",
            mask=red_mask,
            depth_image=depth_image,
            image_message=rgb_message,
            publisher=self._red_publisher,
            debug_image=debug_image,
            box_color=(255, 60, 60),
        )
        self._detect_and_publish(
            color_name="blue",
            mask=blue_mask,
            depth_image=depth_image,
            image_message=rgb_message,
            publisher=self._blue_publisher,
            debug_image=debug_image,
            box_color=(60, 140, 255),
        )

        debug_msg = self._bridge.cv2_to_imgmsg(debug_image, encoding="rgb8")
        debug_msg.header = rgb_message.header
        self._debug_publisher.publish(debug_msg)

    def _detect_and_publish(
        self,
        color_name,
        mask,
        depth_image,
        image_message,
        publisher,
        debug_image,
        box_color,
    ):
        message = PoseArray()
        message.header.stamp = image_message.header.stamp
        message.header.frame_id = "world"

        min_area = int(self.get_parameter("min_component_area").value)
        x_min = float(self.get_parameter("workspace_x_min_meters").value)
        x_max = float(self.get_parameter("workspace_x_max_meters").value)
        y_min = float(self.get_parameter("workspace_y_min_meters").value)
        y_max = float(self.get_parameter("workspace_y_max_meters").value)
        z_min = float(self.get_parameter("workspace_z_min_meters").value)
        z_max = float(self.get_parameter("workspace_z_max_meters").value)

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
            # Den Median der Blob-Tiefe verwenden, um verrauschte Randpixel zu ignorieren
            depth = valid_depth_median(depth_image[component])
            if depth is None:
                continue

            # 2D-Pixel + Tiefe -> 3D-Kamerakoordinatensystem -> 3D-Roboterkoordinatensystem „world“
            point_camera = pixel_to_camera(u, v, depth, self._camera_info.k)
            point_world = camera_to_world(point_camera, translation, rotation)
            wx, wy, wz = (
                float(point_world[0]),
                float(point_world[1]),
                float(point_world[2]),
            )

            # Objekte in den Behältern sowie auf der Tischfläche und dem Boden herausfiltern
            if not inside_sorting_workspace(
                wx, wy, wz, x_min, x_max, y_min, y_max, z_min, z_max
            ):
                continue

            pose = Pose()
            pose.position.x = wx
            pose.position.y = wy
            pose.position.z = wz
            pose.orientation.w = 1.0
            message.poses.append(pose)

            # Begrenzungsrahmen und Mittelpunkt im Debug-Bild einzeichnen
            ys, xs = np.where(component)
            x1, x2 = int(xs.min()), int(xs.max())
            y1, y2 = int(ys.min()), int(ys.max())
            cv2.rectangle(debug_image, (x1, y1), (x2, y2), box_color, 2)
            cv2.circle(debug_image, (int(round(u)), int(round(v))), 3, (0, 255, 0), -1)
            cv2.putText(
                debug_image,
                f"{color_name} ({wx:.2f},{wy:.2f})",
                (x1, max(12, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                box_color,
                1,
                cv2.LINE_AA,
            )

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
