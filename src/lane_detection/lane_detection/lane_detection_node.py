import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from custom_msgs.msg import LaneInfo  # Import the custom message
import cv2
from cv_bridge import CvBridge
import numpy as np
import math


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')

        # Subscribe to the raw image topic
        self.subscription = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',  # Input topic for camera frames
            self.image_callback,
            10
        )

        # Publisher for processed lane-detection image
        self.lane_image_publisher = self.create_publisher(Image, '/lane_image', 10)

        # Publisher for lane information (LaneInfo)
        self.lane_info_publisher = self.create_publisher(LaneInfo, '/lane_info', 10)

        self.get_logger().info("Lane detection node started.")
        self.bridge = CvBridge()

    def image_callback(self, msg):
        # Convert ROS Image message to OpenCV format
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Perform lane detection
        lanes, lane_info = self.detect_lanes(frame)

        # Publish the lane-detection image to /lane_image
        lane_image_msg = self.bridge.cv2_to_imgmsg(lanes, encoding='bgr8')
        self.lane_image_publisher.publish(lane_image_msg)

        # Publish lane information to /lane_info
        self.lane_info_publisher.publish(lane_info)

        # Display the output locally
        cv2.imshow("Lane Detection", lanes)
        cv2.waitKey(1)

    def detect_lanes(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blur, 50, 150)

        mask = np.zeros_like(edges)
        height, width = edges.shape
        polygon = np.array([[
            (0, height),
            (width, height),
            (width // 2, int(height * 0.5))
        ]], np.int32)
        cv2.fillPoly(mask, polygon, 255)
        roi = cv2.bitwise_and(edges, mask)

        lines = cv2.HoughLinesP(roi, 1, np.pi / 180, 50, maxLineGap=50)
        line_image = np.zeros_like(frame)
        lane_markings = []
        lane_angles = []
        curvature_radius = 0.0

        if lines is not None:
            for line in lines:
                x1, y1, x2, y2 = line[0]
                cv2.line(line_image, (x1, y1), (x2, y2), (0, 255, 0), 5)
                lane_markings.append([x1, y1, x2, y2])

                # Calculate angle of the line
                angle = math.degrees(math.atan2(y2 - y1, x2 - x1))
                lane_angles.append(angle)

            # Estimate curvature radius (simplified example)
            if len(lines) > 1:
                curvature_radius = self.estimate_curvature(lane_markings)

        combined = cv2.addWeighted(frame, 0.8, line_image, 1, 1)

        # Prepare LaneInfo message
        lane_info = LaneInfo()
        lane_info.lane_markings = [float(coord) for line in lane_markings for coord in line]
        lane_info.lane_type = 'solid' if len(lane_markings) > 1 else 'dashed'
        lane_info.lane_confidence = 1.0 if lines is not None else 0.0
        lane_info.lane_angle = float(np.mean(lane_angles)) if lane_angles else 0.0
        lane_info.curvature_radius = curvature_radius

        return combined, lane_info

    def estimate_curvature(self, lane_markings):
        # Simple approximation: Use x-coordinates of lane markings for curvature estimation
        x_coords = [line[0] for line in lane_markings] + [line[2] for line in lane_markings]
        curvature_radius = 1 / (np.std(x_coords) + 1e-6)  # Avoid division by zero
        return curvature_radius


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()

    try:
        rclpy.spin(node)  # Keep the node running
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
