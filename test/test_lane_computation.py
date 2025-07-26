import pytest
import rclpy
from visualization_msgs.msg import Marker
from tf_transformations import quaternion_from_euler
from lane_departure.lane_computation_node import LaneComputationNode
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from unittest.mock import MagicMock

@pytest.fixture
def lane_computation_node():
    rclpy.init()
    node = LaneComputationNode()
    mock_logger = MagicMock()
    node.get_logger = MagicMock(return_value=mock_logger) # Mock logger to suppress ROS logs during tests
    node.mock_logger = mock_logger
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_initialization(lane_computation_node): # TC_LC001
    assert lane_computation_node.subscription_odom.topic == '/odom'
    assert lane_computation_node.subscription_marker.topic == '/lane_lines'

def test_lane_computation_workflow(lane_computation_node):
    # Precondition
    assert lane_computation_node.marker_pub.topic == '/lane_points'

    # Test step 1
    odom_msg = create_mock_odom(0.0, 0.0, 0.0)
    lane_computation_node.odom_callback(odom_msg)
    lane_computation_node.transform = create_mock_tf() # map → camera_depth_optical_frame
    lane_points = [(-1.0, 5.0, 0.0), (1.0, 5.0, 0.0)]
    lane_line = create_mock_lane_line(lane_points)
    lane_computation_node.marker_pub.publish = MagicMock()

    # Test step 2
    lane_computation_node.marker_callback(lane_line)

    # Expected result 1
    assert  len(lane_computation_node.left_lane_history)>0

    # Test step 3
    lane_computation_node.timer_callback()

    # Expected result 2
    marker_arg = lane_computation_node.marker_pub.publish.call_args[0][0]
    expected_x = 0.0
    expected_y = 5.0
    assert abs(marker_arg.pose.position.x - expected_x) < 1e-3
    assert abs(marker_arg.pose.position.y - expected_y) < 1e-3

    # Expected result 3
    assert marker_arg.type == Marker.SPHERE
    assert marker_arg.header.frame_id == "map"

    # Expected result 5
    ref_point = marker_arg.pose.position
    lateral_distance = ref_point.x - 0.0  # ego vehicle x = 0
    assert lateral_distance == 0.0  # perfectly centered

def create_mock_tf():
    tf = TransformStamped()
    tf.header.frame_id = "map"
    tf.child_frame_id = "camera_depth_optical_frame"
    tf.transform.translation.x = 0.0
    tf.transform.translation.y = 0.0
    tf.transform.translation.z = 0.0
    tf.transform.rotation.x = 0.0
    tf.transform.rotation.y = 0.0
    tf.transform.rotation.z = 0.0
    tf.transform.rotation.w = 1.0
    return tf

def create_mock_odom(x=0.0, y=0.0, yaw=0.0):
    """ Helper to create a mock Odometry message """
    q_vals = quaternion_from_euler(0, 0, yaw)
    q = Quaternion()
    q.x = q_vals[0]
    q.y = q_vals[1]
    q.z = q_vals[2]
    q.w = q_vals[3]
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.orientation = q

    odom = Odometry()
    odom.header.frame_id = "odom"
    odom.pose.pose = pose
    return odom

def create_mock_lane_line(points):
    """ Simulates a Marker containing 3D lane points """
    marker = Marker()
    marker.header.frame_id = "camera_depth_optical_frame"
    marker.type = Marker.LINE_STRIP
    marker.points = [Point(x=p[0], y=p[1], z=p[2]) for p in points]
    return marker
