import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped
from mujoco_sim_msgs.action import MoveToPose
from mujoco_sim_msgs.srv import MoveGripper
from rclpy.action import ActionClient
from rclpy.node import Node

from task_planning.planning_utils import (
    build_pick_steps,
    build_place_steps,
    build_retreat_steps,
    choose_candidate,
)


class PlanningNode(Node):
    def __init__(self):
        super().__init__("planning_node")

        # Timing, filtering, and pick-and-place height parameters (in seconds / meters)
        self.declare_parameter("planning_period_seconds", 0.5)
        self.declare_parameter("detection_max_age_seconds", 2.0)
        self.declare_parameter("ignore_radius_meters", 0.045)
        self.declare_parameter("approach_height_meters", 0.30)
        self.declare_parameter("clearance_height_meters", 0.35)
        self.declare_parameter("drop_height_meters", 0.20)
        self.declare_parameter("grasp_surface_offset_meters", 0.025)
        self.declare_parameter("minimum_grasp_height_meters", 0.01)

        # Latest detected object poses per color and when they arrived
        self._detection_positions = {"red": [], "blue": []}
        self._detection_received_at = {"red": None, "blue": None}
        self._ignored_positions = []

        # State flags for the asynchronous step queue
        self._active = False
        self._halted = False
        self._current_target = None
        self._grasped_current = False
        self._step_queue = []
        self._last_wait_log = 0.0

        # Subscribe to object detections from the detection container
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

        # Action client for straight-line TCP motion, service client for the gripper
        self._move_client = ActionClient(
            self, MoveToPose, "/mj/move_to_pose"
        )
        self._gripper_client = self.create_client(
            MoveGripper, "/mj/move_gripper"
        )

        # Periodically check for a new object to sort when the robot is idle
        self.create_timer(
            float(self.get_parameter("planning_period_seconds").value),
            self._planning_tick,
        )
        self.get_logger().info("Pick-and-place planning node is ready")

    def _detection_callback(self, color, message):
        # Motion action expects poses in the robot base frame 'world'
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
        # Do not start a new cycle while a motion is running or after an error halt
        if self._active or self._halted:
            return

        # Wait until simulation action and service servers are discoverable
        if not self._move_client.server_is_ready() or not self._gripper_client.service_is_ready():
            now = time.monotonic()
            if now - self._last_wait_log >= 5.0:
                self.get_logger().info(
                    "Waiting for /mj/move_to_pose and /mj/move_gripper"
                )
                self._last_wait_log = now
            return

        # Discard stale detections that might be older than detection_max_age_seconds
        now = time.monotonic()
        max_age = float(self.get_parameter("detection_max_age_seconds").value)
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
        self._grasped_current = False
        self.get_logger().info(
            f"Sorting {color} object at "
            f"({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f})"
        )

        # Start with the pick phase; place steps are queued once object_grasped is confirmed
        x, y, surface_z = position
        self._step_queue = build_pick_steps(
            x=x,
            y=y,
            surface_z=surface_z,
            approach_height=float(
                self.get_parameter("approach_height_meters").value
            ),
            grasp_offset=float(
                self.get_parameter("grasp_surface_offset_meters").value
            ),
            minimum_grasp_height=float(
                self.get_parameter("minimum_grasp_height_meters").value
            ),
        )
        self._run_next_step()

    def _run_next_step(self):
        """Execute the next step in the queue, or finish the cycle if the queue is empty."""
        if not self._step_queue:
            self._finish_cycle()
            return

        step_type, target = self._step_queue.pop(0)
        if step_type == "move":
            self._send_move_goal(self._pose(*target))
        elif step_type == "gripper":
            self._send_gripper_request(target)
        else:
            self._abort(f"Unknown planning step: {step_type}")

    def _send_gripper_request(self, width):
        request = MoveGripper.Request()
        request.width = float(width)
        future = self._gripper_client.call_async(request)
        future.add_done_callback(
            lambda completed: self._on_gripper_response(completed, width)
        )

    def _on_gripper_response(self, future, width):
        exception = future.exception()
        if exception is not None:
            self._abort(f"Gripper service call failed: {exception}")
            return
        response = future.result()
        if not response.success:
            self._abort(f"Gripper command ({width:.3f} m) failed: {response.message}")
            return

        self.get_logger().debug(
            f"Gripper request {width:.3f} m returned width "
            f"{response.width:.3f} m (grasped={response.object_grasped})"
        )

        # When closing to grasp (width == 0.0), check whether an object is actually held
        if width == 0.0:
            color, (x, y, _) = self._current_target
            clearance_z = float(
                self.get_parameter("clearance_height_meters").value
            )
            if response.object_grasped:
                self._grasped_current = True
                drop_z = float(self.get_parameter("drop_height_meters").value)
                self._step_queue = build_place_steps(
                    x, y, color, clearance_z, drop_z
                )
            else:
                self.get_logger().warning(
                    f"No object grasped at ({x:.3f}, {y:.3f}); "
                    "retreating to home pose"
                )
                approach_z = float(
                    self.get_parameter("approach_height_meters").value
                )
                self._step_queue = build_retreat_steps(
                    x, y, approach_z, clearance_z
                )

        self._run_next_step()

    def _send_move_goal(self, pose):
        goal = MoveToPose.Goal()
        goal.target_pose = pose
        future = self._move_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        exception = future.exception()
        if exception is not None:
            self._abort(f"Could not send motion goal: {exception}")
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._abort("Motion action rejected a target pose")
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_move_result)

    def _on_move_result(self, future):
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
        self._run_next_step()

    def _finish_cycle(self):
        color, position = self._current_target
        self._ignore_current_target(color, position)
        # Force waiting for a fresh camera frame while the arm rests at HOME_POSITION
        self._detection_received_at = {"red": None, "blue": None}
        self._active = False
        self._current_target = None
        if self._grasped_current:
            self.get_logger().info(f"Successfully sorted {color} object")

    def _ignore_current_target(self, color, position):
        self._ignored_positions.append((color, position[0], position[1]))

    def _abort(self, reason):
        # Conservative stop: keep current robot/gripper state intact until inspected
        if self._current_target is not None:
            self._ignore_current_target(*self._current_target)
        self._step_queue = []
        self._halted = True
        self._active = False
        self.get_logger().error(
            f"Sorting halted: {reason}. Check the robot and restart the "
            "planning container before continuing."
        )

    @staticmethod
    def _pose(x, y, z):
        # Orientation (x=1, y=0, z=0, w=0) points the gripper straight down at the table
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
