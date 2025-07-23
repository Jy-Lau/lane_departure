import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PointStamped, Point, TransformStamped
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Duration
from tf2_ros import Buffer, TransformListener, BufferCore
from tf2_geometry_msgs import do_transform_point
from collections import deque
from sklearn.decomposition import PCA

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
        self.declare_parameter('offset', 0.2)
        self.offset = self.get_parameter('offset').get_parameter_value().double_value
        self.declare_parameter('lane_width', 0.85)
        self.lane_width = self.get_parameter('lane_width').get_parameter_value().double_value
        self.left_lane_history = deque(maxlen=1)
        self.right_lane_history = deque(maxlen=1)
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
        lane_points = msg.points

        if len(lane_points) <= 0:
            self.get_logger().info("No lane points in received marker.")
            return

        x, y, yaw = self.cur_pose
        tf = TransformStamped()
        tf.header.frame_id = "map"
        tf.child_frame_id = f"{self.car_id}/base_link"
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = 0.0
        q = quaternion_from_euler(0, 0, yaw)
        tf.transform.rotation.x = q[0]
        tf.transform.rotation.y = q[1]
        tf.transform.rotation.z = q[2]
        tf.transform.rotation.w = q[3]

        buffer_core = BufferCore()
        buffer_core.set_transform(tf, "default")
        buffer_core.set_transform(self.transform, "default")

        # Get transform from map → camera_depth_optical_frame
        camera_to_map_tf = buffer_core.lookup_transform(
            "map", "camera_depth_optical_frame", rclpy.time.Time())

        lane_array = np.array([[pt_transformed.point.x, pt_transformed.point.y] for pt in lane_points
                    for pt_transformed in [do_transform_point(pt, camera_to_map_tf)]])

            # Check for sufficient points
        if len(lane_array) < 2:
            self.get_logger().error(f"Insufficient points for PCA.")
            return

        pca = PCA(n_components=2).fit(lane_array)
        principal = pca.components_[0]

        # Ensure consistent direction
        if np.dot(principal, np.mean(lane_array, axis=0)) < 0:
            principal = -principal

        heading = np.array([np.cos(yaw), np.sin(yaw)])
        angle_diff = np.arctan2(principal[1], principal[0]) - np.arctan2(heading[1], heading[0])
        angle_diff = (angle_diff + np.pi) % (2 * np.pi) - np.pi  # wrap to [-π, π]

        if abs(angle_diff) > np.deg2rad(30):
            self.get_logger().info(f"Discard lane markings with angle diff {np.degrees(angle_diff):.2f} deg")
            return  # discard lane, it's not aligned with driving direction

        # Find average of 5 closest points to vehicle
        lane_avg_point = np.mean(lane_array[:min(5, len(lane_array))], axis=0)

        # Calculate signed lateral distance, perpendicular from lane lines to vehicle
        x, y, yaw = self.cur_pose
        # Vehicle front coordinates
        x_f = x + 0.5 * np.cos(yaw)
        y_f = y + 0.5 * np.sin(yaw)

        heading_vec = np.array([np.cos(yaw), np.sin(yaw)])
        pos_vec = lane_avg_point - np.array([x_f, y_f])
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
                f'{self.car_id}/base_link', 'camera_depth_optical_frame',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=3.0)
            )
            self.get_logger().info("Got transform!")
            self.destroy_timer(self.timer)
        except Exception as e:
            self.get_logger().warn(f"Could not transform: {e}")

    def timer_callback(self):
        if len(self.left_lane_history) > 0 and len(self.right_lane_history) > 0:
            right_lane_pt, right_lane_dist = self.right_lane_history[0]
            left_lane_pt, left_lane_dist = self.left_lane_history[0]
            offset = (left_lane_dist - right_lane_dist) / 2
            self.marker_pub.publish(self.create_point_marker(left_lane_pt, 0, [0.0, 1.0, 0.0], "left_lane_point"))   # Green
            self.marker_pub.publish(self.create_point_marker(right_lane_pt, 1, [1.0, 0.0, 0.0], "right_lane_point")) # Red
        elif len(self.left_lane_history) > 0:
            left_lane_pt, left_lane_dist = self.left_lane_history[0]
            offset = left_lane_dist - (self.lane_width / 2)
            self.marker_pub.publish(self.create_point_marker(left_lane_pt, 0, [0.0, 1.0, 0.0], "left_lane_point"))
        elif len(self.right_lane_history) > 0:
            right_lane_pt, right_lane_dist = self.right_lane_history[0]
            offset = (self.lane_width / 2) - right_lane_dist
            self.marker_pub.publish(self.create_point_marker(right_lane_pt, 1, [1.0, 0.0, 0.0], "right_lane_point")) # Red
        else:
            return
    
        if offset >=0.1 and abs(offset) >= self.offset: # Vehicle is drifting towards the right
            self.get_logger().warn(f"Warning: Lane departure shifting towards the right with lateral offset {offset:.2f}m")
        elif offset <0 and abs(offset) >= self.offset: # Vehicle is drifting towards the left
            self.get_logger().warn(f"Warning: Lane departure shifting towards the left with lateral offset {offset:.2f}m")
        else: # Vehicle is within the lane
            self.get_logger().info(f"Vehicle is within the lane with lateral offset {offset:.2f}m")
        
        self.left_lane_history.clear()
        self.right_lane_history.clear()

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