import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
import cv2
import pyrealsense2 as rs
from cv_bridge import CvBridge
import numpy as np
from ament_index_python.packages import get_package_share_directory
import os
import torch
from model.model import TwinLiteNetPlus
import torch.nn.functional as F
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped, Point
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
from message_filters import ApproximateTimeSynchronizer, Subscriber
from visualization_msgs.msg import Marker
import time

class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')
        self.camera_info_sub = self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.camera_info_callback, 10)
        self.cur_pose = None
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.declare_parameter('enable_display', False)
        self.enable_display = self.get_parameter('enable_display').get_parameter_value().bool_value

        self.declare_parameter('da_min_area', 3000)
        self.declare_parameter('ll_min_area', 500)
        self.da_min_area = self.get_parameter('da_min_area').get_parameter_value().integer_value
        self.ll_min_area = self.get_parameter('ll_min_area').get_parameter_value().integer_value
        
        self.declare_parameter('da_epsilon', 0.005)
        self.declare_parameter('ll_epsilon', 0.003)
        self.da_epsilon = self.get_parameter('da_epsilon').get_parameter_value().double_value
        self.ll_epsilon = self.get_parameter('ll_epsilon').get_parameter_value().double_value

        package_path = get_package_share_directory('lane_detection')
        model_file = os.path.join(package_path, 'model', 'model.pth')
        self.declare_parameter('config', 'medium') #nano,small,medium,large
        config = self.get_parameter('config').get_parameter_value().string_value
        # model = TwinLiteNetPlus(config)
        model = TwinLiteNetPlus(config).cuda()
        model.load_state_dict(torch.load(model_file, weights_only=True))
        # model.load_state_dict(torch.load(model_file, map_location='cpu',weights_only=True))
        model.eval()
        self.model = model
        img = torch.zeros((1, 3, 640, 640), device="cpu")  # warm up run
        model(img)

        self.wait_for_transform()
        
        self.marker_pub = self.create_publisher(Marker, '/lane_lines', 10)
        self.image_pub = self.create_publisher(Image, '/segmentation_image', 30)

        color_sub = Subscriber(self, Image, '/camera/camera/color/image_raw')
        depth_sub = Subscriber(self, Image, '/camera/camera/aligned_depth_to_color/image_raw')
        self.sync = ApproximateTimeSynchronizer([color_sub, depth_sub], queue_size=50, slop=0.1)
        self.sync.registerCallback(self.synced_callback)
        self.bridge = CvBridge()

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
        self.cur_pose=(position.x, position.y, yaw)

    def wait_for_transform(self):
        self.get_logger().info("Waiting for transform from map to camera_depth_optical frame...")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        while rclpy.ok():
            try:
                self.transform = self.tf_buffer.lookup_transform(
                    'map', 'camera_depth_optical_frame',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=1.0)
                )
                self.get_logger().info("Got transform!")
                break
            except Exception as e:
                self.get_logger().warn(f"Could not transform: {e}")

    def camera_info_callback(self, msg):
        self.color_intrinsics = rs.intrinsics()
        self.color_intrinsics.width = msg.width
        self.color_intrinsics.height = msg.height
        self.color_intrinsics.ppx = msg.k[2]
        self.color_intrinsics.ppy = msg.k[5]
        self.color_intrinsics.fx = msg.k[0]
        self.color_intrinsics.fy = msg.k[4]
        self.color_intrinsics.model = rs.distortion.inverse_brown_conrady
        self.color_intrinsics.coeffs = [msg.d[i] for i in range(5)]
        self.destroy_subscription(self.camera_info_sub)

    def synced_callback(self, msg_color, msg_depth):
        rgb_frame = self.bridge.imgmsg_to_cv2(msg_color, desired_encoding='bgr8')
        depth_frame = self.bridge.imgmsg_to_cv2(msg_depth, desired_encoding='passthrough')
        self.detect_lanes(rgb_frame, depth_frame)

    def show_seg_result(self, img, result):
        palette = np.random.randint(0, 255, size=(3, 3))
        palette[0] = [0, 0, 0]
        palette[1] = [0, 255, 0]
        palette[2] = [255, 0, 0]
        palette = np.array(palette)
        assert palette.shape[0] == 3 # len(classes)
        assert palette.shape[1] == 3
        assert len(palette.shape) == 2

        color_area = np.zeros((result[0].shape[0], result[0].shape[1], 3), dtype=np.uint8)
        color_area[result[0] == 1] = [0, 255, 0] #Road
        color_area[result[1] == 1] = [255, 0, 0] #Lane
        color_seg = color_area

        # convert to BGR
        color_seg = color_seg[..., ::-1]
        color_mask = np.mean(color_seg, 2)
        img[color_mask != 0] = img[color_mask != 0] * 0.5 + color_seg[color_mask != 0] * 0.5
        img = img.astype(np.uint8)
        img = cv2.resize(img, (1280,720), interpolation=cv2.INTER_LINEAR)
        return img

    def detect_lanes(self, frame, depth):
        start_time = time.time()
        original_h, original_w = frame.shape[:2]
        img = cv2.resize(frame, (640, 640))
        img_rgb=cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img_tensor = torch.from_numpy(img_rgb).permute(2, 0, 1).unsqueeze(0).contiguous()  # [1, 3, H, W]
        # img_tensor = img_tensor.cuda().float() / 255.0
        img_tensor = img_tensor.float() / 255.0

        with torch.no_grad():
            da_seg_out,ll_seg_out = self.model(img_tensor)
        
        da_seg_mask = F.interpolate(da_seg_out, size=(original_h, original_w), mode='bilinear', align_corners=False)
        ll_seg_mask = F.interpolate(ll_seg_out, size=(original_h, original_w), mode='bilinear', align_corners=False)

        _, da_seg_mask = torch.max(da_seg_mask, 1)
        _, ll_seg_mask = torch.max(ll_seg_mask, 1)

        # Convert to numpy
        da_seg_mask = da_seg_mask.squeeze().cpu().numpy().astype(np.uint8)
        ll_seg_mask = ll_seg_mask.squeeze().cpu().numpy().astype(np.uint8)

        ellipse_mask = np.ones((720, 1280), dtype=np.uint8)
        center = (700, 719)
        axes = (700, 70)
        angle = 0
        startAngle = 180
        endAngle = 360

        # Draw filled black half-ellipse to mask the hood region (bottom region that captured the car front)
        cv2.ellipse(ellipse_mask, center, axes, angle, startAngle, endAngle, 0, thickness=-1)

        bottom_mask = np.zeros((720, 1280), dtype=np.uint8)
        start_row = int(720 * 0.65)
        bottom_mask[start_row:, :] = 1
        hood_mask = cv2.bitwise_and(ellipse_mask, bottom_mask)

        da_seg_mask = (da_seg_mask * hood_mask).astype(np.uint8)
        ll_seg_mask = (ll_seg_mask * hood_mask).astype(np.uint8)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        da_seg_mask = cv2.morphologyEx(da_seg_mask, cv2.MORPH_CLOSE, kernel)
        ll_seg_mask = cv2.morphologyEx(ll_seg_mask, cv2.MORPH_CLOSE, kernel)

        # Find contours of connected regions
        contours, _ = cv2.findContours(da_seg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        da_seg_mask_clean = np.zeros_like(da_seg_mask)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.da_min_area:
                continue
            epsilon = self.da_epsilon * cv2.arcLength(cnt, True)
            approx = cv2.approxPolyDP(cnt, epsilon, True)  # approx is Nx1x2 array
            if len(approx) >= 5:
                poly_points = approx.reshape(-1, 2)
                cv2.drawContours(da_seg_mask_clean, [approx], -1, color=1, thickness=-1)

        contours, _ = cv2.findContours(ll_seg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        ll_seg_mask_clean = np.zeros_like(ll_seg_mask)

        lane_lines=[]
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.ll_min_area:
                continue
            epsilon = self.ll_epsilon * cv2.arcLength(cnt, True)  # You can tune epsilon value
            approx = cv2.approxPolyDP(cnt, epsilon, True)  # approx is Nx1x2 array
            if len(approx) >= 4:
                lane_line_pts=[]
                poly_points = approx.reshape(-1, 2)  # shape (N, 2), each row is (x, y)
                cv2.drawContours(ll_seg_mask_clean, [approx], -1, color=1, thickness=-1)
                for (cx, cy) in poly_points:
                    depth_value = depth[cy, cx] * 0.001
                    if depth_value <= 0:
                        continue
                    point_3d = rs.rs2_deproject_pixel_to_point(self.color_intrinsics, [cx, cy], depth_value)
                    point = PointStamped()
                    point.header.stamp = self.get_clock().now().to_msg()
                    point.header.frame_id = 'camera_depth_optical_frame'
                    point.point.x = point_3d[0]
                    point.point.y = point_3d[1]
                    point.point.z = point_3d[2]
                    point_in_map = tf2_geometry_msgs.do_transform_point(point, self.transform) #inverse transform to map frame
                    lane_line_pts.append(point_in_map)
                if len(lane_line_pts) > 0:
                    lane_lines.append(lane_line_pts)
        #Do some processing for the lane_lines to find out the cloest 2 lane lines
        for idx, lane_line_pts in enumerate(lane_lines):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "lane_line"
            marker.id = idx
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD

            marker.scale.x = 0.05  # Line width in meters
            marker.color.a = 1.0
            marker.color.r = 1.0 if idx % 3 == 0 else 0.0
            marker.color.g = 1.0 if idx % 3 == 1 else 0.0
            marker.color.b = 1.0 if idx % 3 == 2 else 0.0

            marker.points = []
            for p in lane_line_pts:
                pt = Point()
                pt.x = p.point.x
                pt.y = p.point.y
                pt.z = p.point.z
                marker.points.append(pt)
            self.marker_pub.publish(marker)

        if self.enable_display:
            # Mask out the region of drivable road segementation that overlaps with lane lines
            da_seg_mask_clean = np.where(ll_seg_mask_clean == 1, 0, da_seg_mask_clean)
            img_vis = self.show_seg_result(frame, (da_seg_mask_clean, ll_seg_mask_clean))
            img_msg = self.bridge.cv2_to_imgmsg(img_vis, encoding='bgr8')
            self.image_pub.publish(img_msg)

        self.get_logger().info(f"Processing time for lane detection: {time.time() - start_time}")

def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
