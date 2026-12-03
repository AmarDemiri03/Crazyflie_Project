import rclpy
from rclpy.node import Node
import time
from rclpy.signals import SignalHandlerOptions
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from crazyflie_interfaces.msg import VelocityWorld
from crazyflie_interfaces.srv import Arm, Takeoff, Land, NotifySetpointsStop


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')

        self.declare_parameter('robot_prefix', '/cf231')
        self.declare_parameter('tag_x', 1.5)   # Start at 1.5 m, then raise to 5.0 m
        self.declare_parameter('tag_y', 0.0)
        self.declare_parameter('flight_z', 0.5)

        prefix = self.get_parameter('robot_prefix').value
        self.tag_dx = float(self.get_parameter('tag_x').value)
        self.tag_dy = float(self.get_parameter('tag_y').value)
        self.flight_z = float(self.get_parameter('flight_z').value)

        # P-controller tuning
        self.kp = 0.8
        self.max_speed = 0.20
        self.arrival_radius = 0.15

        # Live pose & waypoints
        self.pos = None
        self.waypoints = []
        self.wp_index = 0

        # State machine tracking
        self.state = 'INIT'
        self.state_start_time = self.now_sec()

        # Subscriber (SENSE)
        self.create_subscription(PoseStamped, f'{prefix}/pose', self.pose_cb, 10)

        # Publisher (ACT - world-frame velocity)
        self.vel_pub = self.create_publisher(VelocityWorld, f'{prefix}/cmd_velocity_world', 10)

        # Service clients (ACT - high-level commander & brushless arming)
        self.arm_cli = self.create_client(Arm, f'{prefix}/arm')
        self.takeoff_cli = self.create_client(Takeoff, f'{prefix}/takeoff')
        self.land_cli = self.create_client(Land, f'{prefix}/land')
        self.stop_setpoints_cli = self.create_client(
            NotifySetpointsStop, f'{prefix}/notify_setpoints_stop'
        )

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f'Deliberative mission node ready on {prefix}. Waiting for pose...')

    def abort_and_land(self):
        self.get_logger().warn('Ctrl+C detected! Stopping setpoints and landing...')
        stop_req = NotifySetpointsStop.Request()
        stop_req.group_mask = 0
        stop_req.remain_valid_millisecs = 100
        self.stop_setpoints_cli.call_async(stop_req)
        rclpy.spin_once(self, timeout_sec=0.1)
        time.sleep(0.15)

        land_req = Land.Request()
        land_req.group_mask = 0
        land_req.height = 0.04
        land_req.duration = self.make_duration(2.5)
        self.land_cli.call_async(land_req)
        rclpy.spin_once(self, timeout_sec=0.2)
    
            

    # --- Helpers ---
    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self) -> float:
        return self.now_sec() - self.state_start_time

    def set_state(self, new_state: str):
        self.state = new_state
        self.state_start_time = self.now_sec()
        self.get_logger().info(f'State -> {new_state}')

    def clamp(self, value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def make_duration(self, seconds: float) -> Duration:
        sec = int(seconds)
        nanosec = int((seconds - sec) * 1e9)
        return Duration(sec=sec, nanosec=nanosec)

    def publish_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0):
        msg = VelocityWorld()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.vel.x = float(vx)
        msg.vel.y = float(vy)
        msg.vel.z = float(vz)
        msg.yaw_rate = float(yaw_rate)
        self.vel_pub.publish(msg)

    # --- Callback ---
    def pose_cb(self, msg: PoseStamped):
        self.pos = msg.pose.position

    # --- Main 10 Hz State Machine ---
    def control_loop(self):
        # 1. Wait for pose & arm service, lock in home + mock AprilTag waypoints
        if self.state == 'INIT':
            if self.pos is not None and self.arm_cli.service_is_ready():
                home = (self.pos.x, self.pos.y, self.flight_z)
                mock_tag = (self.pos.x + self.tag_dx, self.pos.y + self.tag_dy, self.flight_z)
                self.waypoints = [mock_tag, home]
                self.wp_index = 0

                req = Arm.Request()
                req.arm = True
                self.arm_cli.call_async(req)
                self.set_state('WAIT_IDLE')

        # 2. Let brushless ESCs spin up at idle for 1.5 s, then take off
        elif self.state == 'WAIT_IDLE':
            if self.elapsed() >= 1.5:
                req = Takeoff.Request()
                req.group_mask = 0
                req.height = self.flight_z
                req.duration = self.make_duration(2.5)
                self.takeoff_cli.call_async(req)
                self.set_state('TAKING_OFF')

        # 3. Wait for takeoff to finish
        elif self.state == 'TAKING_OFF':
            if self.elapsed() >= 3.0:
                self.set_state('FLY_TO_WAYPOINT')

        # 4. Deliberative P-controller toward the active waypoint
        elif self.state == 'FLY_TO_WAYPOINT':
            goal_x, goal_y, goal_z = self.waypoints[self.wp_index]
            dx = goal_x - self.pos.x
            dy = goal_y - self.pos.y
            dz = goal_z - self.pos.z

            if abs(dx) < self.arrival_radius and abs(dy) < self.arrival_radius:
                if self.wp_index == 0:
                    # Reached the mock AprilTag position
                    self.set_state('HOLD_AT_TAG')
                else:
                    # Returned home -> hand off to High-Level Commander for landing
                    stop_req = NotifySetpointsStop.Request()
                    stop_req.group_mask = 0
                    stop_req.remain_valid_millisecs = 100
                    self.stop_setpoints_cli.call_async(stop_req)
                    self.set_state('STOP_SETPOINTS')
                return

            vx = self.clamp(self.kp * dx, self.max_speed)
            vy = self.clamp(self.kp * dy, self.max_speed)
            vz = self.clamp(self.kp * dz, 0.3)
            self.publish_velocity(vx, vy, vz)

        # 5. Hover at mock AprilTag for 2.0 s (future Nicla Vision hook), then return home
        elif self.state == 'HOLD_AT_TAG':
            self.publish_velocity(0.0, 0.0, 0.0)
            if self.elapsed() >= 2.0:
                self.wp_index = 1
                self.set_state('FLY_TO_WAYPOINT')

        # 6. Brief pause so velocity setpoints clear before calling Land
        elif self.state == 'STOP_SETPOINTS':
            if self.elapsed() >= 0.2:
                land_req = Land.Request()
                land_req.group_mask = 0
                land_req.height = 0.04
                land_req.duration = self.make_duration(2.5)
                self.land_cli.call_async(land_req)
                self.set_state('LANDING')

        # 7. Wait for landing to settle, then disarm brushless motors
        elif self.state == 'LANDING':
            if self.elapsed() >= 3.0:
                req = Arm.Request()
                req.arm = False
                self.arm_cli.call_async(req)
                self.set_state('DONE')

        elif self.state == 'DONE':
            pass


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.abort_and_land()
    finally:
        node.destroy_node()
        rclpy.shutdown()