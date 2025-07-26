import pytest
import rclpy
from visualization_msgs.msg import Marker
import numpy as np
from unittest.mock import MagicMock, patch, call
import torch
from lane_departure.lane_detection_node import LaneDetectionNode
import pyrealsense2 as rs

@pytest.fixture
def lane_detection_node():
    rclpy.init()
    node = LaneDetectionNode()
    node.get_logger = MagicMock() # Mock logger to suppress ROS logs during tests
 
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_initialization(lane_detection_node): #TC_LD001
    assert lane_detection_node.color_sub.topic == '/camera/camera/color/image_raw' # Expected result 1
    assert lane_detection_node.depth_sub.topic == '/camera/camera/aligned_depth_to_color/image_raw'
    assert lane_detection_node.camera_info_sub.topic == '/camera/camera/color/camera_info'
    assert lane_detection_node.sync is not None # Expected result 2 

def test_lane_detection_workflow(lane_detection_node): #TC_LD002
    # Precondition
    assert lane_detection_node.marker_pub.topic == '/lane_lines'
    assert lane_detection_node.image_pub.topic == '/segmentation_image'
    lane_detection_node.enable_display = True

    # Test step 1
    lane_detection_node.model = MagicMock()
    lane_detection_node.bridge = MagicMock()
    mock_rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
    mock_depth = np.full((720, 1280), 1000, dtype=np.uint16)
    lane_detection_node.bridge.imgmsg_to_cv2.side_effect = [
        mock_rgb,  # color image
        mock_depth  # depth image
    ]
    mock_output = torch.zeros((1, 2, 640, 640)) # Mock output from model
    mock_output[0, 1, 512:640, 150:160] = 1 # Simulate left lane line
    mock_output[0, 1, 512:640, 480:490] = 1 # Simulate right lane line
    lane_detection_node.model = MagicMock()
    lane_detection_node.model.return_value = (None, mock_output)
    lane_detection_node.color_intrinsics = MagicMock()
    rs.rs2_deproject_pixel_to_point = MagicMock(return_value=[1.0, 0.0, 1.0])
    lane_detection_node.marker_pub.publish = MagicMock()
    lane_detection_node.image_pub.publish = MagicMock()

    # Test step 2
    lane_detection_node.detect_lanes(mock_rgb, mock_depth)
    
    # Expected result 1
    marker_args = lane_detection_node.marker_pub.publish.call_args[0][0]
    assert marker_args.header.frame_id == 'camera_depth_optical_frame' 
    
    # Expected result 2
    assert isinstance(marker_args, Marker)
    assert marker_args.type == Marker.LINE_STRIP
    
    # Expected result 3
    assert lane_detection_node.image_pub.publish.called