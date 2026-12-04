#!/usr/bin/env python

import rclpy
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message

from time import sleep
from math import sin, cos, pi

from std_msgs.msg import Empty
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose2D

from crazyflie_interfaces.srv import Arm
from crazyflie_interfaces.srv import Takeoff
from crazyflie_interfaces.srv import Land
from crazyflie_interfaces.srv import GoTo


#Parameters:

#elevation
Z = 0.4

#movement restriction
X_MIN = -2.0
X_MAX =  2.0
Y_MIN = -2.0
Y_MAX =  2.0

#goal reached margins
POS_EPS = 0.01
VEL_EPS = 0.005

#collision handling distances (for multiranger lidars)
COLL_THRESH = 0.2 #avoid collisions closer than this...
COLL_MARGIN = 0.25 #...and then increase to this distance



class Flight(Node):
    def __init__(self):
        super().__init__('Flight')
        self.get_logger().info("Startup")

        self.collision=False

        self.airborne = False

        self.have_position=False
        self.latest_x=0.0
        self.latest_y=0.0

        self.have_dest=False
        self.dest_x=0.0
        self.dest_y=0.0

        #make sure we got position before starting anything else...
        while True:
            success, msg = wait_for_message(Odometry, self, 'cf231/odom', time_to_wait=1.0)
            if success:
                self.odom_callback(msg)
                break
            self.get_logger().info('odom topic not received, waiting again...')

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

        #topic subscribers
        self.dest_sub = self.create_subscription(Pose2D, 'flight/destination', self.dest_callback, 10)
        self.dest_sub = self.create_subscription(Empty, 'flight/stop', self.stop_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, 'cf231/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, 'cf231/odom', self.odom_callback, 10)

        #topic publishers
        self.reach_pub = self.create_publisher(Empty, 'flight/reached', 10)
        self.coll_pub = self.create_publisher(Empty, 'flight/collision', 10)

        self.get_logger().info("Done")


    def scan_callback(self, msg):
        if self.collision:
            return

        nearest=min(msg.ranges)
        if nearest > COLL_THRESH:
            return

        #at least one lidar range is within threshold
        self.get_logger().warning("Near collision, overriding goal")
        self.collision=True

        yaw=0.0 #TODO!
        dx=0.0
        dy=0.0
        for n in range(4):
            dist=msg.ranges[n]
            if dist < COLL_THRESH:
                r=COLL_MARGIN-dist
                dx-=r*cos(-pi+pi/2*n)
                dy-=r*sin(-pi+pi/2*n)

        self.set_goal(self.latest_x+dx, self.latest_y+dy, 0.0, 0)


    def odom_callback(self, msg):
        pos_x=msg.pose.pose.position.x
        pos_y=msg.pose.pose.position.y
        vel_x=msg.twist.twist.linear.x
        vel_y=msg.twist.twist.linear.y

        self.latest_x=pos_x
        self.latest_y=pos_y

        if not self.have_dest:
            return

        #print((self.dest_x-pos_x)**2 + (self.dest_y-pos_y)**2) #for tuning...
        if (self.dest_x-pos_x)**2 + (self.dest_y-pos_y)**2 < POS_EPS:
            #print(vel_x**2 + vel_y**2) #for tuning...
            if vel_x**2 + vel_y**2 < VEL_EPS:
                if self.collision:
                    self.collision=False
                    self.get_logger().info("Avoided collision by reaching goal at (%f, %f), publishing"
                                           % (self.dest_x,  self.dest_y))

                    #TODO: only publish if overriding requested destination?
                    self.coll_pub.publish(Empty())
                else:
                    self.get_logger().info("Reached goal at (%f, %f), publishing" % (self.dest_x,  self.dest_y))
                    self.reach_pub.publish(Empty())

                self.have_dest=False



    def arm_and_takeof(self):
        self.get_logger().info("Taking off")
        req = Arm.Request()
        req.arm = True
        rclpy.spin_until_future_complete(self, self.arm_cli.call_async(req))
        sleep(3.0)
        #self.arm_cli.call_async(req)

        req = Takeoff.Request()
        req.height = Z
        req.duration.sec = 3
        req.duration.nanosec = 0
        rclpy.spin_until_future_complete(self, self.takeof_cli.call_async(req))
        sleep(3.5)
        #self.takeof_cli.call_async(req)

    def set_goal(self, x, y, yaw, duration):
        x_clamped = min(max(x, X_MIN), X_MAX)
        y_clamped = min(max(y, Y_MIN), Y_MAX)

        self.dest_x=x_clamped
        self.dest_y=y_clamped
        self.have_dest=True

        if x != x_clamped:
            self.get_logger().warning("Clamped x to ", x_clamped)

        if y != y_clamped:
            self.get_logger().warning("Clamped y to ", y_clamped)


        sec=int(duration)
        nanosec=int((duration-sec)*1000000000)

        req = GoTo.Request()
        req.relative = False
        req.goal.x = float(x_clamped)
        req.goal.y = float(y_clamped)
        req.goal.z = float(Z)
        req.yaw = float(yaw)
        req.duration.sec = sec
        req.duration.nanosec = nanosec
        self.goto_cli.call_async(req)


    def goto(self, x, y, yaw=0.0):
        self.set_goal(x, y, yaw, 3.1)

    def dest_callback(self, msg):
        if self.collision:
            self.get_logger().warning("Ignoring destination request due to ongoing collision avoidance")
            return

        self.get_logger().info("Received new goal at (%f, %f)" % (msg.x,  msg.y))
        self.goto(msg.x, msg.y, msg.theta)

    def stop_callback(self, msg):
        self.get_logger().info("stop")
        self.set_goal(self.latest_x, self.latest_y, 0.0, 0)


    def land_and_disarm(self):
        print("Performing safe landing...")
        req = Land.Request()
        req.height = 0.04
        req.duration.sec = 5
        req.duration.nanosec = 0
        rclpy.spin_until_future_complete(self, self.land_cli.call_async(req))
        
        #self.land_cli.call_async(req)


        sleep(5)
        print("Landing done, disarming. ")
        req = Arm.Request()
        req.arm = False

        rclpy.spin_until_future_complete(self, self.arm_cli.call_async(req))
        #self.arm_cli.call_async(req)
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
