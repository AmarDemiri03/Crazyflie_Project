import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Empty


class DeliberativeNavigator(Node):
    """High-level mission planner for the Crazyflie 2.1

    Decides *where* to go next and how to recover when a waypoint is blocked,
    while delegating flight execution (goTo), safety limits, obstacle dodging,
    and takeoff/landing to Mats' reactive pilot node.
    """

    def __init__(self):
        super().__init__('deliberative_navigator')

        # --- Pilot Interface (update topic names & types to match Mats' pilot) ---
        # Sends target (x, y, theta) goals to the pilot node.
        self.dest_pub = self.create_publisher(Pose2D, '/destination', 10)
        # Triggered when the pilot confirms the Crazyflie reached the current goal.
        self.create_subscription(Empty, '/pilot/reached', self.on_reached, 10)
        # Triggered when the pilot stops because an obstacle blocks the path.
        self.create_subscription(
            Empty, '/pilot/obstacle_stopped', self.on_obstacle_stopped, 10
        )

        # --- Mission Waypoints & Progress State ---
        # List of target waypoints as (x_meters, y_meters, yaw_radians).
        self.waypoints = [
            (1.0, 0.0, 0.0),
            (1.0, 1.0, math.pi / 2.0),
            (0.0, 1.0, math.pi),
            (0.0, 0.0, 0.0),
        ]
        self.wp_index = 0                # Index of the current target waypoint
        self.waiting_for_pilot = False   # True only while a goal is actively being flown
        self.obstacle_retries = 0        # How many nudge retries we used on current waypoint
        self.max_retries = 2             # Max nudge attempts before skipping a waypoint

        # Wait 2.0s on startup so subscriptions/pilot are ready, then send waypoint 0.
        self.start_timer = self.create_timer(2.0, self.send_next_goal_once)

    def send_next_goal_once(self):
        """Cancel the startup timer and publish the very first waypoint."""
        self.start_timer.cancel()
        self.publish_current_waypoint()

    def publish_current_waypoint(
        self, x_override=None, y_override=None, yaw_override=None
    ):
        """Publish the active waypoint (or a nudged override) as a Pose2D goal."""
        # Stop publishing once every waypoint in the mission list has been handled.
        if self.wp_index >= len(self.waypoints):
            self.get_logger().info('All mission waypoints completed.')
            self.waiting_for_pilot = False
            return

        x, y, yaw = self.waypoints[self.wp_index]

        # Populate Pose2D: use override values when nudging around an obstacle.
        msg = Pose2D()
        msg.x = float(x_override if x_override is not None else x)
        msg.y = float(y_override if y_override is not None else y)
        msg.theta = float(yaw_override if yaw_override is not None else yaw)

        self.dest_pub.publish(msg)
        self.waiting_for_pilot = True
        self.get_logger().info(
            f'Sent goal #{self.wp_index}: '
            f'x={msg.x:.2f}, y={msg.y:.2f}, yaw={msg.theta:.2f}'
        )

    def on_reached(self, _msg: Empty):
        """Handle arrival confirmation from the pilot and advance to next waypoint."""
        # Ignore arrival events if we are not currently waiting on an active goal.
        if not self.waiting_for_pilot:
            return

        self.get_logger().info(f'Reached waypoint #{self.wp_index}.')
        self.waiting_for_pilot = False
        self.obstacle_retries = 0
        self.wp_index += 1
        self.publish_current_waypoint()

    def on_obstacle_stopped(self, _msg: Empty):
        """Handle an obstacle stop by nudging slightly or skipping the waypoint."""
        # Ignore obstacle events if no goal is currently active.
        if not self.waiting_for_pilot:
            return

        self.obstacle_retries += 1
        self.get_logger().warn(
            f'Pilot stopped for obstacle on waypoint #{self.wp_index} '
            f'(attempt {self.obstacle_retries}/{self.max_retries}).'
        )

        if self.obstacle_retries <= self.max_retries:
            # Alternate nudging y by +0.35m and -0.35m to try an offset around the obstacle.
            x, y, yaw = self.waypoints[self.wp_index]
            nudge_y = y + (0.35 if self.obstacle_retries % 2 == 1 else -0.35)
            self.publish_current_waypoint(
                x_override=x, y_override=nudge_y, yaw_override=yaw
            )
        else:
            # Too many blocked attempts: skip this waypoint and continue the mission.
            self.get_logger().warn(f'Skipping blocked waypoint #{self.wp_index}.')
            self.waiting_for_pilot = False
            self.obstacle_retries = 0
            self.wp_index += 1
            self.publish_current_waypoint()


def main(args=None):
    """Initialize ROS 2, spin the deliberative node, and shut down cleanly."""
    rclpy.init(args=args)
    node = DeliberativeNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Allow clean exit on Ctrl+C without printing a stack trace.
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()