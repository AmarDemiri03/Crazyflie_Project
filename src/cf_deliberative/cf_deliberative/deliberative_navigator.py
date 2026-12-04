import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Empty


class DeliberativeNavigator(Node):
    """High-level waypoint planner for the Crazyflie 2.1.

    Picks the next waypoint and retries or skips if a leg gets blocked,
    while letting the flight node handle actual flying, bounds, dodging,
    takeoff, and landing.
    """

    def __init__(self):
        super().__init__('deliberative_navigator')

        # --- Flight Node Topics ---
        # Send next (x, y, yaw) goal to the flight node.
        self.dest_pub = self.create_publisher(Pose2D, 'flight/destination', 10)
        # Fires when the flight node reaches the current goal.
        self.create_subscription(Empty, 'flight/reached', self.on_reached, 10)
        # Fires when the flight node avoids/stops for something close.
        self.create_subscription(Empty, 'flight/collision', self.on_obstacle_stopped, 10)

        # --- Mission State ---
        # Target waypoints as (x_meters, y_meters, yaw_radians).
        self.waypoints = [
            (1.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (2.0, 1.0, 0.0),
            (0.0, 0.0, 0.0),
        ]
        self.wp_index = 0                # Current waypoint index
        self.waiting_for_pilot = False   # True while waiting on a goal to finish
        self.obstacle_retries = 0        # Retries used on the current waypoint
        self.max_retries = 2             # Retries before skipping to next waypoint

        # Wait 2s on startup so topics connect, then send waypoint 0.
        self.start_timer = self.create_timer(2.0, self.send_next_goal_once)

    def send_next_goal_once(self):
        """Send the first waypoint once after startup."""
        self.start_timer.cancel()
        self.publish_current_waypoint()

    def publish_current_waypoint(self):
        """Publish the current waypoint, or finish if the list is done."""
        if self.wp_index >= len(self.waypoints):
            self.get_logger().info('All mission waypoints completed.')
            self.waiting_for_pilot = False
            return

        x, y, yaw = self.waypoints[self.wp_index]

        msg = Pose2D()
        msg.x = float(x)
        msg.y = float(y)
        msg.theta = float(yaw)

        self.dest_pub.publish(msg)
        self.waiting_for_pilot = True
        self.get_logger().info(
            f'Sent goal #{self.wp_index}: '
            f'x={msg.x:.2f}, y={msg.y:.2f}, yaw={msg.theta:.2f}'
        )

    def on_reached(self, _msg: Empty):
        """Move to the next waypoint when the current one is reached."""
        if not self.waiting_for_pilot:
            return

        self.get_logger().info(f'Reached waypoint #{self.wp_index}.')
        self.waiting_for_pilot = False
        self.obstacle_retries = 0
        self.wp_index += 1
        self.publish_current_waypoint()

    def on_obstacle_stopped(self, _msg: Empty):
        """Retry the current waypoint on a collision event, or skip it."""
        if not self.waiting_for_pilot:
            return

        self.obstacle_retries += 1
        self.get_logger().warn(
            f'Obstacle event on waypoint #{self.wp_index} '
            f'(attempt {self.obstacle_retries}/{self.max_retries}).'
        )

        if self.obstacle_retries <= self.max_retries:
            self.publish_current_waypoint()
        else:
            self.get_logger().warn(f'Skipping blocked waypoint #{self.wp_index}.')
            self.waiting_for_pilot = False
            self.obstacle_retries = 0
            self.wp_index += 1
            self.publish_current_waypoint()


def main(args=None):
    """Spin the node and exit cleanly on Ctrl+C."""
    rclpy.init(args=args)
    node = DeliberativeNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()