#!/usr/bin/env python3
"""
Autonomous Delivery Manager node for the AutoNav rover.

Executes autonomous LiDAR-based navigation between locations using Nav2 and
actuates the motorized cargo chamber lid (open -> dwell -> close) at pickup
and drop-off without spawning simulated cargo objects.

Services:
    /chamber/set_lid (autonav_msgs/srv/SetChamberLid): Open or close chamber lid

Actions:
    /deliver_item (autonav_msgs/action/DeliverItem): Execute delivery mission

Publishing Topics:
    /delivery/status (std_msgs/String): Current delivery state
    /chamber_lid_controller/joint_trajectory (trajectory_msgs/JointTrajectory): Lid trajectory

:author: Bijoy Sarkar
"""

import threading
import time

from autonav_msgs.action import DeliverItem
from autonav_msgs.srv import SetChamberLid
from builtin_interfaces.msg import Duration as MsgDuration
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


LID_OPEN_RAD = -1.45
LID_CLOSED_RAD = 0.0
LID_JOINT_NAME = 'chamber_lid_joint'


class DeliveryManager(Node):
    """Manages motorized cargo chamber actuation and autonomous LiDAR deliveries."""

    def __init__(self):
        super().__init__('delivery_manager')

        self.declare_parameter('slam', True)
        self.declare_parameter('load_dwell_seconds', 4.0)
        self.declare_parameter('unload_dwell_seconds', 4.0)

        self.use_slam = self.get_parameter('slam').value
        self.load_dwell = float(self.get_parameter('load_dwell_seconds').value)
        self.unload_dwell = float(self.get_parameter('unload_dwell_seconds').value)

        self.cb_group = ReentrantCallbackGroup()
        self.lid_position = 0.0
        self.lid_lock = threading.Lock()
        self.mission_lock = threading.Lock()
        self.nav2_ready = False

        self.status_pub = self.create_publisher(String, '/delivery/status', 10)
        self.lid_traj_pub = self.create_publisher(
            JointTrajectory, '/chamber_lid_controller/joint_trajectory', 10
        )
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            10,
            callback_group=self.cb_group,
        )

        self.lid_srv = self.create_service(
            SetChamberLid,
            '/chamber/set_lid',
            self._handle_set_lid,
            callback_group=self.cb_group,
        )

        self.deliver_action_server = ActionServer(
            self,
            DeliverItem,
            '/deliver_item',
            execute_callback=self._execute_delivery,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self.cb_group,
        )

        self.navigator = BasicNavigator('delivery_navigator')
        threading.Thread(target=self._wait_for_nav2_ready, daemon=True).start()

        self._publish_status('IDLE')
        self.get_logger().info('Delivery Manager initialized (waiting for Nav2 activation...)')

    def _wait_for_nav2_ready(self):
        """Wait until Nav2 is active without blocking service/node startup."""
        localizer = 'slam_toolbox' if self.use_slam else 'amcl'
        try:
            self.navigator.waitUntilNav2Active(localizer=localizer)
            self.nav2_ready = True
            self.get_logger().info(f'Nav2 active (localizer={localizer}); ready for deliveries.')
        except Exception as exc:  # pylint: disable=broad-except
            self.get_logger().error(f'Failed while waiting for Nav2: {exc}')

    def _joint_state_callback(self, msg: JointState):
        """Track the current angle of chamber_lid_joint."""
        if LID_JOINT_NAME in msg.name:
            idx = msg.name.index(LID_JOINT_NAME)
            with self.lid_lock:
                self.lid_position = msg.position[idx]

    def _publish_status(self, state_text: str):
        """Publish delivery status text to /delivery/status."""
        msg = String()
        msg.data = state_text
        self.status_pub.publish(msg)

    def set_chamber_lid(self, open_lid: bool, duration_sec: float = 1.2) -> bool:
        """Command the motorized cargo chamber lid open or closed and wait for completion."""
        target = LID_OPEN_RAD if open_lid else LID_CLOSED_RAD
        traj = JointTrajectory()
        traj.joint_names = [LID_JOINT_NAME]

        point = JointTrajectoryPoint()
        point.positions = [target]
        point.velocities = [0.0]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        point.time_from_start = MsgDuration(sec=sec, nanosec=nsec)
        traj.points = [point]

        self.lid_traj_pub.publish(traj)

        deadline = time.monotonic() + duration_sec + 1.5
        while rclpy.ok() and time.monotonic() < deadline:
            with self.lid_lock:
                pos = self.lid_position
            if abs(pos - target) < 0.08:
                return True
            time.sleep(0.05)

        with self.lid_lock:
            final_pos = self.lid_position
        self.get_logger().warn(
            f'Lid target {target:.2f} rad reached {final_pos:.2f} rad before timeout'
        )
        return True

    def _handle_set_lid(self, request: SetChamberLid.Request, response: SetChamberLid.Response):
        """Service handler for /chamber/set_lid."""
        action_str = 'open' if request.open else 'close'
        self.get_logger().info(f'Received request to {action_str} cargo chamber lid')
        ok = self.set_chamber_lid(request.open)
        response.success = ok
        response.message = (
            f'Cargo chamber lid is now {"OPEN" if request.open else "CLOSED"}'
            if ok
            else f'Failed to {action_str} cargo chamber lid'
        )
        return response

    def _goal_callback(self, goal_request: DeliverItem.Goal):
        """Accept delivery goals if Nav2 is ready and no mission is currently running."""
        if not self.nav2_ready:
            self.get_logger().warn('Rejecting delivery goal: Nav2 is still initializing.')
            return GoalResponse.REJECT
        if self.mission_lock.locked():
            self.get_logger().warn('Rejecting delivery goal: another delivery is in progress.')
            return GoalResponse.REJECT
        self.get_logger().info(
            f'Accepted delivery: "{goal_request.item_name}" -> {goal_request.dropoff_room}'
        )
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        """Allow mission cancellation."""
        return CancelResponse.ACCEPT

    def _navigate_to(self, pose: PoseStamped, state_name: str, goal_handle) -> tuple[bool, str]:
        """Navigate autonomously via Nav2/LiDAR to a target pose while streaming feedback."""
        pose.header.stamp = self.get_clock().now().to_msg()
        if not pose.header.frame_id:
            pose.header.frame_id = 'map'

        self.navigator.clearAllCostmaps()
        self.navigator.goToPose(pose)

        feedback = DeliverItem.Feedback()
        feedback.state = state_name

        while rclpy.ok() and not self.navigator.isTaskComplete():
            if goal_handle.is_cancel_requested:
                self.navigator.cancelTask()
                return (False, 'CANCELED')

            nav_fb = self.navigator.getFeedback()
            if nav_fb:
                feedback.distance_remaining = float(nav_fb.distance_remaining)
                goal_handle.publish_feedback(feedback)
            time.sleep(0.2)

        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            return (True, 'SUCCEEDED')
        if result == TaskResult.CANCELED:
            return (False, 'CANCELED')
        return (False, 'FAILED')

    def _publish_feedback(self, goal_handle, state_name: str, distance: float = 0.0):
        """Publish both action feedback and topic status."""
        fb = DeliverItem.Feedback()
        fb.state = state_name
        fb.distance_remaining = float(distance)
        goal_handle.publish_feedback(fb)
        self._publish_status(state_name)

    def _dwell_with_cancel(self, seconds: float, goal_handle) -> bool:
        """Wait for dwell seconds while checking for cancellation."""
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return False
            time.sleep(0.1)
        return True

    def _execute_delivery(self, goal_handle):
        """Execute: (optional pickup nav) -> open lid -> wait -> close -> nav to goal -> open -> wait -> close."""
        goal = goal_handle.request
        item = goal.item_name.strip() or 'Item'
        result = DeliverItem.Result()

        with self.mission_lock:
            # 1. Optional navigation to pickup location
            if not goal.skip_pickup_nav:
                self._publish_feedback(goal_handle, 'CLOSING_CHAMBER')
                self.set_chamber_lid(False)

                self._publish_feedback(goal_handle, f'NAVIGATING_TO_PICKUP ({goal.pickup_room})')
                ok, status = self._navigate_to(
                    goal.pickup_pose, f'NAVIGATING_TO_PICKUP ({goal.pickup_room})', goal_handle
                )
                if not ok:
                    if status == 'CANCELED':
                        goal_handle.canceled()
                    else:
                        goal_handle.abort()
                    result.success = False
                    result.message = f'Failed to reach pickup location {goal.pickup_room}: {status}'
                    self._publish_status('IDLE')
                    return result

            # 2. Open cargo chamber for loading, wait, then close
            self._publish_feedback(goal_handle, f'OPENING_CHAMBER_FOR_LOAD ({item})')
            self.set_chamber_lid(True)

            self._publish_feedback(goal_handle, f'WAITING_TO_LOAD ({self.load_dwell:.0f}s)')
            if not self._dwell_with_cancel(self.load_dwell, goal_handle):
                self.set_chamber_lid(False)
                goal_handle.canceled()
                result.success = False
                result.message = 'Delivery canceled during loading.'
                self._publish_status('IDLE')
                return result

            self._publish_feedback(goal_handle, 'CLOSING_CHAMBER')
            self.set_chamber_lid(False)

            # 3. Autonomous LiDAR navigation to destination (dynamic Nav2 planning)
            self._publish_feedback(goal_handle, f'NAVIGATING_TO_DESTINATION ({goal.dropoff_room})')
            ok, status = self._navigate_to(
                goal.dropoff_pose, f'NAVIGATING_TO_DESTINATION ({goal.dropoff_room})', goal_handle
            )
            if not ok:
                if status == 'CANCELED':
                    goal_handle.canceled()
                else:
                    goal_handle.abort()
                result.success = False
                result.message = f'Failed to reach destination {goal.dropoff_room}: {status}'
                self._publish_status('IDLE')
                return result

            # 4. Open cargo chamber at destination, wait for unloading, then close
            self._publish_feedback(goal_handle, f'ARRIVED_OPENING_CHAMBER ({goal.dropoff_room})')
            self.set_chamber_lid(True)

            self._publish_feedback(goal_handle, f'WAITING_TO_UNLOAD ({self.unload_dwell:.0f}s)')
            if not self._dwell_with_cancel(self.unload_dwell, goal_handle):
                self.set_chamber_lid(False)
                goal_handle.canceled()
                result.success = False
                result.message = 'Delivery canceled during unloading.'
                self._publish_status('IDLE')
                return result

            self._publish_feedback(goal_handle, 'CLOSING_CHAMBER')
            self.set_chamber_lid(False)

            self._publish_feedback(goal_handle, 'COMPLETED')
            goal_handle.succeed()
            result.success = True
            result.message = f'Delivered "{item}" to {goal.dropoff_room}!'
            self._publish_status('IDLE')
            return result


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
