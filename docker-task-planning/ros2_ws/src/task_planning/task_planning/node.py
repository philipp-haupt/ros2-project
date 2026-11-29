import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped
from mujoco_sim_msgs.action import MoveToPose
from mujoco_sim_msgs.srv import MoveGripper
from rclpy.action import ActionClient
from rclpy.node import Node

from task_planning.planning_utils import (
    BIN_POSITIONS,
    WORKCELL_TRANSIT_POSITION,
    choose_candidate,
    grasp_height,
)


class PlanningNode(Node):
    def __init__(self):
        super().__init__("planning_node")
        self.declare_parameter("planning_period_seconds", 0.5)
        self.declare_parameter("detection_max_age_seconds", 2.0)
        self.declare_parameter("ignore_radius_meters", 0.045)
        self.declare_parameter("approach_height_meters", 0.30)
        self.declare_parameter("clearance_height_meters", 0.35)
        self.declare_parameter("drop_height_meters", 0.20)
        self.declare_parameter("grasp_surface_offset_meters", 0.025)
        self.declare_parameter("minimum_grasp_height_meters", 0.01)

        self._detection_positions = {"red": [], "blue": []}
        self._detection_received_at = {"red": None, "blue": None}
        self._ignored_positions = []
        self._active = False
        self._halted = False
        self._current_target = None
        self._last_wait_log = 0.0

        self.create_subscription(
            PoseArray,
            "/detect_red_object",
            lambda message: self._detection_callback("red", message),
            10,
        )
        self.create_subscription(
            PoseArray,
            "/detect_blue_object",
            lambda message: self._detection_callback("blue", message),
            10,
        )
        self._move_client = ActionClient(
            self, MoveToPose, "/mj/move_to_pose"
        )
        self._gripper_client = self.create_client(
            MoveGripper, "/mj/move_gripper"
        )
        self.create_timer(
            float(self.get_parameter("planning_period_seconds").value),
            self._planning_tick,
        )
        self.get_logger().info("Pick-and-place planning node is ready")

    def _detection_callback(self, color, message):
        if message.header.frame_id != "world":
            self.get_logger().warning(
                f"Ignoring {color} detections in frame "
                f"'{message.header.frame_id}'; expected 'world'"
            )
            return
        self._detection_positions[color] = [
            (pose.position.x, pose.position.y, pose.position.z)
            for pose in message.poses
        ]
        self._detection_received_at[color] = time.monotonic()

    def _planning_tick(self):
        if self._active or self._halted:
            return
        if not self._move_client.server_is_ready() or not self._gripper_client.service_is_ready():
            now = time.monotonic()
            if now - self._last_wait_log >= 5.0:
                self.get_logger().info(
                    "Waiting for /mj/move_to_pose and /mj/move_gripper"
                )
                self._last_wait_log = now
            return

        now = time.monotonic()
        max_age = float(
            self.get_parameter("detection_max_age_seconds").value
        )
        fresh_detections = {}
        for color, positions in self._detection_positions.items():
            received_at = self._detection_received_at[color]
            fresh_detections[color] = (
                positions
                if received_at is not None and now - received_at <= max_age
                else []
            )
        candidate = choose_candidate(
            fresh_detections,
            self._ignored_positions,
            float(self.get_parameter("ignore_radius_meters").value),
        )
        if candidate is None:
            return

        color, position = candidate
        self._active = True
        self._current_target = (color, position)
        self.get_logger().info(
            f"Sorting {color} object at "
            f"({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f})"
        )
        self._start_pick_and_place(color, position)

    def _start_pick_and_place(self, color, position):
        self._call_gripper(
            0.085,
            lambda response: self._on_opened(color, position, response),
        )

    def _on_opened(self, color, position, response):
        if not response.success:
            self._abort(f"Could not open gripper: {response.message}")
            return
        x, y, surface_z = position
        approach_z = max(
            float(self.get_parameter("approach_height_meters").value),
            surface_z
            + float(self.get_parameter("minimum_grasp_height_meters").value),
        )
        grasp_z = grasp_height(
            surface_z,
            float(
                self.get_parameter("grasp_surface_offset_meters").value
            ),
            float(self.get_parameter("minimum_grasp_height_meters").value),
        )
        approach_pose = self._pose(x, y, approach_z)
        grasp_pose = self._pose(x, y, grasp_z)
        self._move_to(
            approach_pose,
            lambda: self._move_to(
                grasp_pose,
                lambda: self._close_on_object(
                    color, position, approach_pose
                ),
            ),
        )

    def _close_on_object(self, color, position, approach_pose):
        self._call_gripper(
            0.0,
            lambda response: self._on_closed(
                color, position, approach_pose, response
            ),
        )

    def _on_closed(self, color, position, approach_pose, response):
        if not response.success:
            self._abort(f"Gripper close failed: {response.message}")
            return
        if not response.object_grasped:
            self.get_logger().warning(
                f"No object grasped at ({position[0]:.3f}, "
                f"{position[1]:.3f}); returning to approach height"
            )
            self._move_to(
                approach_pose,
                lambda: self._finish_without_grasp(
                    color, position
                ),
            )
            return

        x, y, _ = position
        clearance_z = float(
            self.get_parameter("clearance_height_meters").value
        )
        clearance_pose = self._pose(x, y, clearance_z)
        transit_pose = self._pose(*WORKCELL_TRANSIT_POSITION, clearance_z)
        bin_x, bin_y = BIN_POSITIONS[color]
        transfer_pose = self._pose(bin_x, bin_y, clearance_z)
        drop_pose = self._pose(
            bin_x,
            bin_y,
            float(self.get_parameter("drop_height_meters").value),
        )
        self._move_to(
            clearance_pose,
            lambda: self._move_to(
                transit_pose,
                lambda: self._move_to(
                    transfer_pose,
                    lambda: self._move_to(
                        drop_pose,
                        lambda: self._release_in_bin(
                            color, position, clearance_pose
                        ),
                    ),
                ),
            ),
        )

    def _release_in_bin(self, color, position, clearance_pose):
        self._call_gripper(
            0.085,
            lambda response: self._on_released(
                color, position, clearance_pose, response
            ),
        )

    def _on_released(self, color, position, clearance_pose, response):
        if not response.success:
            self._abort(f"Could not release object: {response.message}")
            return
        self._move_to(
            clearance_pose,
            lambda: self._finish_successfully(color, position),
        )

    def _finish_without_grasp(self, color, position):
        self._ignore_current_target(color, position)
        self._active = False
        self._current_target = None

    def _finish_successfully(self, color, position):
        self._ignore_current_target(color, position)
        self._active = False
        self._current_target = None
        self.get_logger().info(f"Successfully sorted {color} object")

    def _ignore_current_target(self, color, position):
        self._ignored_positions.append((color, position[0], position[1]))

    def _abort(self, reason):
        if self._current_target is not None:
            self._ignore_current_target(*self._current_target)
        self._halted = True
        self._active = False
        self.get_logger().error(
            f"Sorting halted: {reason}. Check the robot and restart the "
            "planning container before continuing."
        )

    def _call_gripper(self, width, on_success):
        request = MoveGripper.Request()
        request.width = width
        future = self._gripper_client.call_async(request)
        future.add_done_callback(
            lambda completed: self._gripper_response(
                completed, width, on_success
            )
        )

    def _gripper_response(self, future, width, on_success):
        exception = future.exception()
        if exception is not None:
            self._abort(f"Gripper service call failed: {exception}")
            return
        response = future.result()
        self.get_logger().debug(
            f"Gripper request {width:.3f} m returned width "
            f"{response.width:.3f} m"
        )
        on_success(response)

    def _move_to(self, pose, on_success):
        goal = MoveToPose.Goal()
        goal.target_pose = pose
        future = self._move_client.send_goal_async(goal)
        future.add_done_callback(
            lambda completed: self._goal_response(completed, on_success)
        )

    def _goal_response(self, future, on_success):
        exception = future.exception()
        if exception is not None:
            self._abort(f"Could not send motion goal: {exception}")
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._abort("Motion action rejected a target pose")
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda completed: self._motion_result(completed, on_success)
        )

    def _motion_result(self, future, on_success):
        exception = future.exception()
        if exception is not None:
            self._abort(f"Motion action failed: {exception}")
            return
        wrapped_result = future.result()
        result = wrapped_result.result
        if (
            wrapped_result.status != GoalStatus.STATUS_SUCCEEDED
            or not result.success
        ):
            self._abort(f"Motion failed: {result.message}")
            return
        on_success()

    @staticmethod
    def _pose(x, y, z):
        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.x = 1.0
        pose.pose.orientation.w = 0.0
        return pose


def main(args=None):
    rclpy.init(args=args)
    node = PlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
