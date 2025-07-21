import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PointStamped, Point
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Duration
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
from collections import deque

class LaneComputationNode(Node):
    def __init__(self):
        super().__init__('lane_computation_node')

        self.transform = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer=self.create_timer(0.25, self.wait_for_transform)
        self.cur_pose = None

        self.declare_parameter('car_id', 11)
        self.car_id = self.get_parameter('car_id').get_parameter_value().integer_value
        self.left_lane_history = deque(maxlen=10)
        self.right_lane_history = deque(maxlen=10)
        self.marker_pub = self.create_publisher(Marker, '/lane_points', 10)
        self.create_timer(0.25, self.timer_callback)
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.subscription_marker = self.create_subscription(Marker, '/lane_lines', self.marker_callback, 10)

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
        self.cur_pose=(position.x, position.y, yaw)
    
    def marker_callback(self, msg):
        if self.cur_pose is None or self.transform is None:
            self.get_logger().warn("Current vehicle pose or transform not available yet.")
            return
        # Extract lane points
        lane_points = msg.points  # List of geometry_msgs/Point

        if len(lane_points) <= 0:
            self.get_logger().info("No lane points in received marker.")
            return

        # Convert to NumPy array
        lane_array = np.array([[pt_transformed.point.x, pt_transformed.point.y] for pt in lane_points 
                               for pt_transformed in [tf2_geometry_msgs.do_transform_point(pt, self.transform)]])

        # Find average of 5 closest points to vehicle
        lane_avg_point = np.mean(lane_array[:min(5, len(lane_array))], axis=0)

        # Calculate signed lateral distance, perpendicular from lane lines to vehicle
        x, y, yaw = self.cur_pose
        heading_vec = np.array([np.cos(yaw), np.sin(yaw)])
        pos_vec = lane_avg_point - np.array([x, y])
        signed_lateral_distance = np.cross(heading_vec, pos_vec)

        if signed_lateral_distance <0:
            last_right_lane=(lane_avg_point, abs(signed_lateral_distance))
            self.right_lane_history.append(last_right_lane)
        else:
            last_left_lane=(lane_avg_point, abs(signed_lateral_distance))
            self.left_lane_history.append(last_left_lane)

    def wait_for_transform(self):
        self.get_logger().info("Waiting for transform from map to camera_depth_optical frame...")
        try:
            self.transform = self.tf_buffer.lookup_transform(
                'map', 'camera_depth_optical_frame',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=3.0)
            )
            self.get_logger().info("Got transform!")
            self.destroy_timer(self.timer)
        except Exception as e:
            self.get_logger().warn(f"Could not transform: {e}")

    def timer_callback(self):
        if self.cur_pose is None or len(self.left_lane_history)<=0 or len(self.right_lane_history)<=0:
            return
        
        right_lane_pt, right_lane_dist = self.right_lane_history[0]
        left_lane_pt, left_lane_dist = self.left_lane_history[0]

        try:
            fl_wheel_tf = self.tf_buffer.lookup_transform('map', f'{self.car_id}/fl_wheel', rclpy.time.Time())
            fr_wheel_tf = self.tf_buffer.lookup_transform('map', f'{self.car_id}/fr_wheel', rclpy.time.Time())

            fl_x = fl_wheel_tf.transform.translation.x
            fl_y = fl_wheel_tf.transform.translation.y
            fr_x = fr_wheel_tf.transform.translation.x
            fr_y = fr_wheel_tf.transform.translation.y

            _, _, yaw = self.cur_pose
            heading_vec = np.array([np.cos(yaw), np.sin(yaw)])

            left_pos_vec = left_lane_pt - np.array([fl_x, fl_y])
            signed_left_lateral_distance = np.cross(heading_vec, left_pos_vec)
            right_pos_vec = right_lane_pt - np.array([fr_x, fr_y])
            signed_right_lateral_distance = np.cross(heading_vec, right_pos_vec)

            if signed_left_lateral_distance < 0 or signed_right_lateral_distance > 0:
                # Vehicle is outside the lane boundaries — raise alert
                self.get_logger().warn(f"Warning: Vehicle has crossed lane boundaries! Previous right lane lateral distance is {right_lane_dist}, left lane lateral distance is {left_lane_dist}")
            else:
                # Vehicle is within the lane
                self.get_logger().info(f"Vehicle is within the lane, with the distance between both lane lines: {abs(right_lane_dist) + abs(left_lane_dist)}")
        except Exception as e:
            self.get_logger().warn(f"Could not get fl_wheel or fr_wheel transform: {e}")
        
        self.marker_pub.publish(self.create_point_marker(left_lane_pt, 0, [0.0, 1.0, 0.0], "left_lane_point"))   # Green
        self.marker_pub.publish(self.create_point_marker(right_lane_pt, 1, [1.0, 0.0, 0.0], "right_lane_point")) # Red

    def create_point_marker(self, point_np, marker_id, color_rgb, ns):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Position
        marker.pose.position.x = point_np[0]
        marker.pose.position.y = point_np[1]
        marker.pose.position.z = 0.1  # slightly above ground
        marker.pose.orientation.w = 1.0

        # Size
        marker.scale.x = 0.03
        marker.scale.y = 0.03
        marker.scale.z = 0.03

        # Color
        marker.color.r = color_rgb[0]
        marker.color.g = color_rgb[1]
        marker.color.b = color_rgb[2]
        marker.color.a = 1.0

        marker.lifetime = Duration(sec=0, nanosec=0)
        return marker
        
def main(args=None):
    rclpy.init(args=args)
    node = LaneComputationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()