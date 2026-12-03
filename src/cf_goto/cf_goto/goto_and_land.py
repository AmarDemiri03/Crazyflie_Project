#!/usr/bin/env python3
"""
Take off and hover at 40 cm, then fly through waypoints received on a topic, one by one.

Expected message: std_msgs/Float32MultiArray, flat list of x y pairs (meters, world frame):
    data: [x1, y1, x2, y2, x3, y3, ...]

Flow: reset estimator -> takeoff -> HOVER and wait for array -> goTo each point
      -> land at the last point -> next (different) array: take off again from there.

Usage:
    ros2 run <your_pkg> goto_and_land
    ros2 run <your_pkg> goto_and_land --topic /Pose2DArray --speed 0.3 --cf cf231

Test publish:
    ros2 topic pub --once /Pose2DArray std_msgs/msg/Float32MultiArray "{data: [0.5, 0.0, 0.5, 0.5, 0.0, 0.5]}"
"""

import sys, argparse
import numpy as np
import rclpy
from std_msgs.msg import Float32MultiArray
from crazyflie_py import Crazyswarm


FLIGHT_HEIGHT    = 0.4    # m (40 cm)
TAKEOFF_DURATION = 2.5    # s
LAND_HEIGHT      = 0.04   # m (a few cm above ground, as in the API docs)
LAND_DURATION    = 3.0    # s
MIN_GOTO_TIME    = 4.0    # s, never ask goTo for something faster than this
HOVER_AT_POINT   = 1.0    # s, pause at each waypoint


def parse_args():
    parser = argparse.ArgumentParser(description='Crazyflie: hover, follow waypoints from a topic, then land')
    parser.add_argument('--topic', type=str, default='/Pose2DArray', help='Waypoint topic (Float32MultiArray)')
    parser.add_argument('--speed', type=float, default=0.3, help='Average travel speed [m/s]')
    parser.add_argument('--cf', type=str, default=None, help='Crazyflie name (e.g. cf231). Default: first one')
    # parse_known_args so ROS 2 args (--ros-args ...) don't break argparse
    args, _ = parser.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    return args


def main():
    args = parse_args()

    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    server = swarm.allcfs          # this is an rclpy Node, timeHelper.sleep() spins it

    if args.cf is not None:
        if args.cf not in server.crazyfliesByName:
            print(f"Crazyflie '{args.cf}' not found. Available: {list(server.crazyfliesByName.keys())}")
            return
        cf = server.crazyfliesByName[args.cf]
    else:
        cf = server.crazyflies[0]

    # --- WAYPOINT SUBSCRIBER ---
    state = {'pending': None, 'last_done': None}

    def waypoint_callback(msg):
        data = list(msg.data)
        if len(data) == 0 or len(data) % 2 != 0:
            server.get_logger().warn(f'Waypoint array must be [x1, y1, x2, y2, ...], got {len(data)} values')
            return
        points = [(data[i], data[i + 1]) for i in range(0, len(data), 2)]
        # Ignore repeats of the route we already flew (publishers often resend the same array)
        if points == state['last_done'] or points == state['pending']:
            return
        state['pending'] = points
        server.get_logger().info(f'Received {len(points)} waypoints: {points}')

    server.create_subscription(Float32MultiArray, args.topic, waypoint_callback, 10)

    def take_off():
        print("Taking off...")
        cf.takeoff(targetHeight=FLIGHT_HEIGHT, duration=TAKEOFF_DURATION)
        timeHelper.sleep(TAKEOFF_DURATION + 0.5)
        pos = cf.get_position()
        print(f"Hovering at x={pos[0]:.2f}  y={pos[1]:.2f}  z={pos[2]:.2f}")

    def land_here():
        print("Landing...")
        cf.land(targetHeight=LAND_HEIGHT, duration=LAND_DURATION)
        timeHelper.sleep(LAND_DURATION + 0.5)
        print("Landed.\n")

    def fly_to(x, y):
        start = np.array(cf.get_position())
        if not np.any(start):   # no pose received -> assume above initial position
            start = np.array(cf.initialPosition, dtype=float)
            start[2] = FLIGHT_HEIGHT

        goal = np.array([x, y, FLIGHT_HEIGHT])
        distance = float(np.linalg.norm(goal - start))
        goto_duration = max(MIN_GOTO_TIME, distance / args.speed)
        print(f"  -> ({x:.2f}, {y:.2f})  {distance:.2f} m in {goto_duration:.1f} s")

        cf.goTo(goal, 0.0, goto_duration, relative=False)
        timeHelper.sleep(goto_duration + HOVER_AT_POINT)

        pos = cf.get_position()
        print(f"     reached x={pos[0]:.2f}  y={pos[1]:.2f}  z={pos[2]:.2f}")

    print(f"\n=== WAYPOINT FOLLOWER ({cf.prefix}) ===")
    print(f"Listening on: {args.topic}  (std_msgs/Float32MultiArray: [x1, y1, x2, y2, ...])")
    print(f"Height: {FLIGHT_HEIGHT * 100:.0f} cm   Speed: {args.speed} m/s")
    print("Ctrl+C : land and quit")
    print("===============================\n")

    is_flying = False
    try:
        # --- RESET ESTIMATOR ONCE AT STARTUP (removes drift accumulated on the ground) ---
        cf.setParam('kalman.resetEstimation', 1)
        timeHelper.sleep(0.1)
        cf.setParam('kalman.resetEstimation', 0)
        timeHelper.sleep(2.0)   # let the Kalman filter converge

        ground = cf.get_position()
        print(f"Start position (estimator): x={ground[0]:.2f}  y={ground[1]:.2f}  z={ground[2]:.2f}")
        if abs(ground[2]) > 0.15:
            print("WARNING: z is not ~0 on the ground -> state estimate looks wrong, not taking off.")
            return

        # --- TAKEOFF AND HOVER FIRST ---
        take_off()
        is_flying = True

        while rclpy.ok():
            # --- HOVER / WAIT FOR WAYPOINTS (sleep spins the node, so the callback runs) ---
            print("Waiting for waypoints...")
            while rclpy.ok() and state['pending'] is None:
                timeHelper.sleep(0.1)

            points = state['pending']
            state['pending'] = None

            # Landed after a previous route -> take off again from where we are
            if not is_flying:
                take_off()
                is_flying = True

            # --- FLY THROUGH POINTS ONE BY ONE ---
            for i, (x, y) in enumerate(points):
                print(f"Waypoint {i + 1}/{len(points)}")
                fly_to(x, y)

            # --- LAND AT THE LAST POINT ---
            land_here()
            is_flying = False
            state['last_done'] = points

    except KeyboardInterrupt:
        print("\nCtrl+C -> landing in place")
        if is_flying:
            land_here()

    except Exception as e:
        print(f"\nError: {e} -> landing in place")
        if is_flying:
            land_here()

    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()