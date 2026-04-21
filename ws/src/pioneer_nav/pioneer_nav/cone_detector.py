#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
import message_filters

class ConeDetector(Node):
    def __init__(self):
        super().__init__('cone_detector')
        self.bridge = CvBridge()
        self.latest_depth = None  # cache the latest depth frame

        self.create_subscription(Image, '/camera/image', self.rgb_callback, 10)
        self.create_subscription(Image, '/camera/depth_image', self.depth_callback, 10)

        self.mask_pub = self.create_publisher(Image, '/cone_mask', 10)
        self.get_logger().info("Cone Detector Node Started")

    def depth_callback(self, depth_msg):
        # Just cache the latest depth frame whenever it arrives
        self.latest_depth = self.bridge.imgmsg_to_cv2(depth_msg, "32FC1")

    def rgb_callback(self, rgb_msg):
        color_frame = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")

        hsv = cv2.cvtColor(color_frame, cv2.COLOR_BGR2HSV)

        h, w = hsv.shape[:2]

        # Center pixel debug
        sample = hsv[h//2, w//2]
        self.get_logger().info(f"Center pixel HSV: H={sample[0]}, S={sample[1]}, V={sample[2]}")

        # Grid sample across the frame to find where orange actually is
        for row in [h//4, h//2, 3*h//4]:
            for col in [w//4, w//2, 3*w//4]:
                px = hsv[row, col]
                self.get_logger().info(f"HSV at ({col},{row}): H={px[0]}, S={px[1]}, V={px[2]}")

        # Orange mask (two ranges for hue wrap-around)
        mask1 = cv2.inRange(hsv, np.array([0,   120, 70]), np.array([25,  255, 255]))
        mask2 = cv2.inRange(hsv, np.array([160, 120, 70]), np.array([180, 255, 255]))
        mask  = cv2.bitwise_or(mask1, mask2)

        # Debug: check if any pixels are passing the threshold at all
        self.get_logger().info(f"mask1 nonzero: {cv2.countNonZero(mask1)}")
        self.get_logger().info(f"mask2 nonzero: {cv2.countNonZero(mask2)}")
        self.get_logger().info(f"combined mask nonzero: {cv2.countNonZero(mask)}")

        kernel = np.ones((7, 7), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        for c in contours:
            if cv2.contourArea(c) > 200:
                M = cv2.moments(c)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    cv2.circle(color_frame, (cx, cy), 5, (0, 255, 0), -1)

                    # Only use depth if we have a cached frame
                    if self.latest_depth is not None:
                        dist = self.latest_depth[cy, cx]
                        if not np.isnan(dist) and not np.isinf(dist):
                            self.get_logger().info(f"Cone detected at ({cx},{cy}). Distance: {dist:.2f}m")
                    else:
                        self.get_logger().info(f"Cone detected at ({cx},{cy}). No depth yet.")

        mask_msg = self.bridge.cv2_to_imgmsg(mask, "mono8")
        self.mask_pub.publish(mask_msg)

        cv2.imshow("Detection Feed", color_frame)
        cv2.imshow("Mask Debug", mask)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = ConeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()