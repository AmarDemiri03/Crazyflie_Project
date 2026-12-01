import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan


class SensorNode(Node):
    def __init__(self):
        super().__init__('sensor_node')

        # Stored sensor state 
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.ranges = []  # Multi-ranger order is typically [back, right, front, left]

        # Subscribers (SENSE)
        self.create_subscription(PoseStamped, '/cf231/pose', self.pose_cb, 10)
        self.create_subscription(LaserScan, '/cf231/scan', self.scan_cb, 10)


        # 5 Hz timer 
        self.timer = self.create_timer(0.2, self.decision_loop)
        self.get_logger().info('Ground test node ready. Waiting for telemetry...')

    def pose_cb(self, msg: PoseStamped):
        # Extract x, y, z from msg.pose.position
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.z = msg.pose.position.z

    def scan_cb(self, msg: LaserScan):
        # Save the raw list of distances (in meters)
        self.ranges = list(msg.ranges)

    def decision_loop(self):
        # Dont run logic until we have received at least one scan
        if len(self.ranges) < 4:
            return

        # TODO 1: Pull out front, left, and right from self.ranges.
        # Tip: Start by printing the whole self.ranges list so you can
        # verify with your hand which index (0, 1, 2, 3) is front/left/right.
        front = self.ranges[2]

        # TODO 2: Decide what the drone WOULD do based on `front` and `self.x`:
        # - If front < 0.45 (and > 0.0): action = "FRONT BLOCKED -> DODGE"
        # - Else if self.x >= 4.5:       action = "IN TARGET ZONE -> SEARCH TAG"
        # - Else:                        action = "CLEAR -> FLY FORWARD"
        action = "TODO"

        # TODO 3: Log your position, front distance, and chosen action
        self.get_logger().info(
            f'Pos(x={self.x:.2f}, y={self.y:.2f}, z={self.z:.2f}) | '
            f'Ranges={[round(r, 2) for r in self.ranges]} | Action: {action}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = SensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()