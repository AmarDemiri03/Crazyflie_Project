import sys, select, termios, tty, math, time
import rclpy
from crazyflie_interfaces.msg import Hover
from crazyflie_py import Crazyswarm

def main():
    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    cf = swarm.allcfs.crazyflies[0]

    # --- NATIVE ROS 2 HOVER PUBLISHER ---
    prefix = getattr(cf, 'prefix', '/cf1')
    if not prefix.startswith('/'):
        prefix = '/' + prefix
        
    topic_name = prefix + '/cmd_hover'
    
    pub_node = rclpy.create_node('dji_teleop_node')
    hover_pub = pub_node.create_publisher(Hover, topic_name, 10)

    def set_hover(vx, vy, yaw_rate=0.0):
        msg = Hover()
        msg.vx = float(vx)
        msg.vy = float(vy)
        msg.yaw_rate = float(yaw_rate)
        msg.z_distance = 1.0  
        hover_pub.publish(msg)
        rclpy.spin_once(pub_node, timeout_sec=0.0)

    def move_step(vx, vy):
        for _ in range(5):
            set_hover(vx, vy)
            timeHelper.sleep(0.05)
        set_hover(0.0, 0.0)

    def spin_step(yaw_rate):
        """Spins the drone at the target rate for 0.25s, then stops."""
        for _ in range(5):
            set_hover(0.0, 0.0, yaw_rate)
            timeHelper.sleep(0.05)
        set_hover(0.0, 0.0, 0.0)


    # Note due to some reason I could not manage to accept continous inputs using WASD so I had to do it in incraments
    print("\r\n=== CONTROL LAYOUT ===")
    print(f"Broadcasting direct to: {topic_name}")
    print("[T] : Takeoff")
    print("[Q] : Land & Quit (or Ctrl+C)")
    print("[W/A/S/D] : Tap to bump 10cm in any direction")
    print("[J] / [L] : Tap to spin 30° Left / Right (Yaw)")
    print("[C] : Draw an autonomous circle!")
    print("===============================\r\n")
    
    step_speed = 0.4  
    is_flying = False

    settings = termios.tcgetattr(sys.stdin)
    
    try:
        tty.setraw(sys.stdin.fileno())
        
        while True:
            rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
            key = sys.stdin.read(1).lower() if rlist else ''
            
            # --- SMOOTH LANDING ---
            if key == 'q' or key == '\x03':
                print("\r\nLanding...\r\n")
                if is_flying:
                    cf.notifySetpointsStop()
                    timeHelper.sleep(0.1)
                    cf.land(targetHeight=0.04, duration=3.0)
                    timeHelper.sleep(3.0)
                break
                
            elif key == 't' and not is_flying:
                print("\r\nTaking off...\r\n")
                cf.takeoff(targetHeight=1.0, duration=2.0)
                timeHelper.sleep(2.0)
                is_flying = True
                
            # --- TRANSLATION BUMPS ---
            elif key == 'w': move_step(step_speed, 0.0)
            elif key == 's': move_step(-step_speed, 0.0)
            elif key == 'a': move_step(0.0, step_speed)
            elif key == 'd': move_step(0.0, -step_speed)
                
            # --- YAW BUMPS ---
            elif key == 'j': spin_step(120.0)  # Spin Left
            elif key == 'l': spin_step(-120.0) # Spin Right
                
            elif key == 'c' and is_flying:
                print("\r\nExecuting Math Circle...\r\n")
                circle_speed = 0.6 
                for i in range(120): 
                    t_math = i / 20.0
                    set_hover(circle_speed * math.cos(t_math), circle_speed * math.sin(t_math))
                    timeHelper.sleep(0.05)
                set_hover(0.0, 0.0)

            else:
                if is_flying:
                    set_hover(0.0, 0.0)

            timeHelper.sleep(0.05)
            
    except Exception as e:
        print(f"\r\nEmergency Stop / Error: {e}\r\n")
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

if __name__ == '__main__':
    main()