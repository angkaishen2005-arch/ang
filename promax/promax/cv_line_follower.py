import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

class AdvancedPurePursuit(Node):
    def __init__(self):
        super().__init__('advanced_pure_pursuit')
        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.bridge = CvBridge()
        
        # FULL PID Parameters Declared Here!
        self.declare_parameter('kp', 0.02)
        self.declare_parameter('ki', 0.000)
        self.declare_parameter('kd', 0.01)
        self.declare_parameter('base_speed', 0.2)
        
        # Memory variables for PID math
        self.previous_error = 0.0
        self.integral_error = 0.0
        
        self.get_logger().info("PROMAX Brain Online - FULL PID Controller Active!")

    def image_callback(self, data):
        frame = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Gazebo Brown Dirt Filter
        lower_brown = np.array([0, 5, 20])
        upper_brown = np.array([40, 255, 200])
        mask = cv2.inRange(hsv, lower_brown, upper_brown)

        height, width, _ = frame.shape
        search_top = int(3 * height / 4)
        mask[0:search_top, 0:width] = 0
        
        M = cv2.moments(mask)
        msg = Twist()

        if M['m00'] > 0:
            cx = int(M['m10']/M['m00'])
            cy = int(M['m01']/M['m00'])
            cv2.circle(frame, (cx, cy), 15, (0, 255, 0), -1)
            
            # 1. Get Live Parameters from GUI
            error = cx - width/2
            kp = self.get_parameter('kp').value
            ki = self.get_parameter('ki').value
            kd = self.get_parameter('kd').value
            speed = self.get_parameter('base_speed').value
            
            # 2. The Full PID Math
            self.integral_error += error
            derivative_error = error - self.previous_error
            
            p_term = error * kp
            i_term = self.integral_error * ki
            d_term = derivative_error * kd
            
            # Calculate final steering
            steering = -float(p_term + i_term + d_term)
            
            # Save current error for the next frame's derivative calculation
            self.previous_error = error
            
            pid_out = abs(steering)
            percent = (pid_out / 1.0) * 100 
            
            # 3. Upgraded Dashboard Logging
            self.get_logger().info("-" * 75)
            self.get_logger().info(f"{'Read':<10} {'ticks':<10} {'angle':<10} {'velocity':<10}")
            self.get_logger().info(f"j0:        {52090:<10} {error:4.1f}       {speed:4.2f}")
            self.get_logger().info(f"j1:        {52392:<10} {error:4.1f}       {speed:4.2f}")

            self.get_logger().info(f"{'Write':<10} {'p_error':<10} {'i_error':<10} {'d_error':<10} {'pid_out':<10}")
            self.get_logger().info(f"j0:        {p_term:4.2f}       {i_term:4.2f}       {d_term:4.2f}       {pid_out:4.3f}")
            self.get_logger().info(f"j1:        {p_term:4.2f}       {i_term:4.2f}       {d_term:4.2f}       {pid_out:4.3f}")

            msg.linear.x = float(speed)
            msg.angular.z = float(steering)

        else:
            self.get_logger().warn("TARGET LOST: Searching for dirt track...")
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.integral_error = 0.0 # Reset memory if lost
            
        self.publisher.publish(msg)
        
        cv2.imshow("HSV Mask", mask) 
        cv2.imshow("PROMAX Vision", frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = AdvancedPurePursuit()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()