#!/usr/bin/env python

import rclpy
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message

from tf_transformations import euler_from_quaternion

from time import sleep
from math import sin, cos, pi, sqrt

from std_msgs.msg import Empty
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose2D

from crazyflie_interfaces.srv import Arm
from crazyflie_interfaces.srv import Takeoff
from crazyflie_interfaces.srv import Land
from crazyflie_interfaces.srv import GoTo


#
#Parameters:
#

#elevation
Z_HIGH = 0.4 #normal height
Z_LOW  = 0.1 #descend height (pick up/deliver height)
Z_MIN  = 0.01 #closest to ground/landing height

#movement restriction
X_MIN = -2.0
X_MAX =  2.0
Y_MIN = -2.0
Y_MAX =  2.0

#goal reached margins
POS_EPS = 0.01 #meters squared
YAW_EPS = 0.1 #radians
VEL_EPS = 0.005 #m/s squared

#collision handling distances (for multiranger lidars)
COLL_THRESH = 0.2 #avoid collisions closer than this...
COLL_MARGIN = 0.25 #...and then increase to this distance

#duration for goto when stopping or avoiding obstacle
EMERGENCY_DURATION = 0.01

#for calculating goto duration time
TIME_MIN  = 1.0 #always take at least these many seconds
TIME_POS  = 5.0 #seconds per meter of movement
TIME_ELEV = 15.0 #seconds per meter of elevation change
TIME_YAW  = 3.0 #seconds per radian of rotation



class Flight(Node):
    def __init__(self):
        super().__init__('Flight')
        self.get_logger().info("Startup")

        self.collision=False

        self.latest_x=0.0
        self.latest_y=0.0
        self.latest_z=0.0
        self.latest_yaw=0.0

        self.have_dest=False
        self.desired_elevation=Z_HIGH

        #make sure we got position before starting anything else...
        while True:
            success, msg = wait_for_message(Odometry, self, 'cf231/odom', time_to_wait=1.0)
            if success:
                self.odom_callback(msg)
                break
            self.get_logger().info('odom topic not received, waiting again...')

        #set current position as target (if descending without a target)
        self.dest_x=self.latest_x
        self.dest_y=self.latest_y
        self.dest_z=self.desired_elevation
        self.dest_yaw=self.latest_yaw

        #client connections (services)
        self.arm_cli = self.create_client(Arm, 'cf231/arm')
        self.takeof_cli = self.create_client(Takeoff, 'cf231/takeoff')
        self.land_cli = self.create_client(Land, 'cf231/land')
        self.goto_cli = self.create_client(GoTo, 'cf231/go_to')

        while not self.arm_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('arm service not available, waiting again...')

        while not self.takeof_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('takeof service not available, waiting again...')

        while not self.land_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('land service not available, waiting again...')

        while not self.goto_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('go_to service not available, waiting again...')

        #topic subscribers for deliberate instructions
        self.dest_sub = self.create_subscription(Pose2D, 'flight/destination', self.dest_callback, 10)
        self.dest_sub = self.create_subscription(Bool, 'flight/descend', self.descend_callback, 10)
        self.dest_sub = self.create_subscription(Empty, 'flight/stop', self.stop_callback, 10)

        #topic subscribers for self control
        self.scan_sub = self.create_subscription(LaserScan, 'cf231/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, 'cf231/odom', self.odom_callback, 10)

        #topic publishers
        self.reach_pub = self.create_publisher(Empty, 'flight/reached', 10)
        self.coll_pub = self.create_publisher(Empty, 'flight/collision', 10)

        self.get_logger().info("Done")


    #
    #Topic callbacks:
    #

    def scan_callback(self, msg):
        if self.collision:
            return

        nearest=min(msg.ranges)
        if nearest > COLL_THRESH:
            return

        #at least one lidar range is within threshold
        self.get_logger().warning("Near collision, overriding goal")
        self.collision=True

        dx=0.0
        dy=0.0
        for n in range(4):
            dist=msg.ranges[n]
            if dist < COLL_THRESH:
                r=COLL_MARGIN-dist
                angle=-pi+pi/2*n+self.latest_yaw
                dx-=r*cos(angle)
                dy-=r*sin(angle)

        new_x=self.latest_x+dx
        new_y=self.latest_y+dy
        self.get_logger().warning("New goal set to (%f, %f, %f)" % (new_x, new_y, self.latest_z))
        self.set_goal(new_x, new_y, self.latest_z, self.latest_yaw, EMERGENCY_DURATION)


    def odom_callback(self, msg):
        pos_x=msg.pose.pose.position.x
        pos_y=msg.pose.pose.position.y
        pos_z=msg.pose.pose.position.z
        vel_x=msg.twist.twist.linear.x
        vel_y=msg.twist.twist.linear.y

        q=msg.pose.pose.orientation
        _, _, yaw=euler_from_quaternion([q.x,q.y,q.z,q.w])

        self.latest_x=pos_x
        self.latest_y=pos_y
        self.latest_z=pos_z
        self.latest_yaw=yaw

        if not self.have_dest:
            return

        #uncomment for tuning epsilons
        #print("POS:",(self.dest_x-pos_x)**2 + (self.dest_y-pos_y)**2)
        #print("YAW:",self.angle_diff(self.dest_yaw,yaw))
        #print("VEL:",vel_x**2 + vel_y**2)

        if (self.dest_x-pos_x)**2 + (self.dest_y-pos_y)**2 + (self.dest_z-pos_z)**2 > POS_EPS:
            return

        if abs(self.angle_diff(self.dest_yaw,yaw)) > YAW_EPS:
            return

        if vel_x**2 + vel_y**2 > VEL_EPS:
            return

        if self.collision:
            self.collision=False
            self.get_logger().info("Avoided collision by reaching goal at (%f, %f, %f), publishing"
                                   % (self.dest_x,  self.dest_y, self.dest_z))

            #TODO: only publish if overriding a requested destination?
            self.coll_pub.publish(Empty())
        else:
            self.get_logger().info("Reached goal at (%f, %f, %f), publishing"
                                   % (self.dest_x,  self.dest_y,  self.dest_z))
            self.reach_pub.publish(Empty())

        self.have_dest=False

    def dest_callback(self, msg):
        if self.collision:
            self.get_logger().warning("Ignoring destination request due to ongoing collision avoidance")
            return

        self.get_logger().info("Received new goal at (%f, %f)" % (msg.x,  msg.y))
        self.goto(msg.x, msg.y, msg.theta)

    def descend_callback(self, msg):
        if msg.data:
            self.desired_elevation=Z_LOW
            self.get_logger().info("Descending to %f" % (self.desired_elevation))
        else:
            self.desired_elevation=Z_HIGH
            self.get_logger().info("Ascending to %f" % (self.desired_elevation))

        #reuse latest goal, to apply changed elevation (or to resume elevation change if stopped by collision)
        self.goto(self.dest_x, self.dest_y, self.dest_yaw)


    def stop_callback(self, msg):
        self.get_logger().warning("Emergency stop!")
        self.set_goal(self.latest_x, self.latest_y, self.latest_z, self.latest_yaw, EMERGENCY_DURATION)
        self.collision=True
        self.have_dest=False


    #
    #Utility methods:
    #

    def set_goal(self, x, y, z, yaw, duration):
        x_clamped = min(max(x, X_MIN), X_MAX)
        y_clamped = min(max(y, Y_MIN), Y_MAX)
        z_clamped = max(z, Z_MIN)

        self.dest_x=x_clamped
        self.dest_y=y_clamped
        self.dest_z=z_clamped
        self.dest_yaw=yaw
        self.have_dest=True

        if x != x_clamped:
            self.get_logger().warning("Clamped x to %f" % x_clamped)

        if y != y_clamped:
            self.get_logger().warning("Clamped y to %f" % y_clamped)

        if z != z_clamped:
            self.get_logger().warning("Clamped z to %f" % z_clamped)

        #increase duration by elevation difference, if necessary
        duration=max(duration, TIME_ELEV*abs(z_clamped-self.latest_z))

        sec=int(duration)
        nanosec=int((duration-sec)*1000000000)

        req = GoTo.Request()
        req.relative = False
        req.goal.x = float(x_clamped)
        req.goal.y = float(y_clamped)
        req.goal.z = float(z_clamped)
        req.yaw = float(yaw)
        req.duration.sec = sec
        req.duration.nanosec = nanosec
        self.goto_cli.call_async(req)

    #calculate difference of two angles, in [-pi,pi) (modulo 2pi)
    def angle_diff(self,a,b):
        diff=a-b
        return ((diff+pi)%(2*pi))-pi

    #set goal, with automatic calculation of flight duration
    def goto(self, x, y, yaw):
        dpos=sqrt((x-self.latest_x)**2 + (y-self.latest_y)**2)
        dyaw=abs(self.angle_diff(yaw,self.latest_yaw))
        duration=max(TIME_MIN, TIME_POS*dpos, TIME_YAW*dyaw)
        self.set_goal(x, y, self.desired_elevation, yaw, duration)


    #
    #Startup/shutdown methods:
    #

    def arm_and_takeof(self):
        self.get_logger().info("Taking off")
        req = Arm.Request()
        req.arm = True
        rclpy.spin_until_future_complete(self, self.arm_cli.call_async(req))
        sleep(3.0)

        req = Takeoff.Request()
        req.height = self.desired_elevation
        req.duration.sec = 3
        req.duration.nanosec = 0
        rclpy.spin_until_future_complete(self, self.takeof_cli.call_async(req))
        sleep(3.5)

    def land_and_disarm(self):
        print("Performing safe landing...")
        req = Land.Request()
        req.height = Z_MIN
        req.duration.sec = 5
        req.duration.nanosec = 0
        rclpy.spin_until_future_complete(self, self.land_cli.call_async(req))

        sleep(5)
        print("Landing done, disarming. ")
        req = Arm.Request()
        req.arm = False

        rclpy.spin_until_future_complete(self, self.arm_cli.call_async(req))
        print("Done!\n")


def main():
    rclpy.init()
    node = Flight()
    node.arm_and_takeof()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\nIntercepting SIGINT, stopping\n")
        pass
    finally:
        node.land_and_disarm()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
