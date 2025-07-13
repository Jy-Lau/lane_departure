import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
from ament_index_python.packages import get_package_share_directory
import os
import torch
from model.model import TwinLiteNetPlus
import torch.nn.functional as F

class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')
        package_path = get_package_share_directory('lane_detection')
        model_file = os.path.join(package_path, 'model', 'model.pth')
        self.declare_parameter('config', 'medium') #nano,small,medium,large
        config = self.get_parameter('config').get_parameter_value().string_value
        model = TwinLiteNetPlus(config).cuda()
        model.load_state_dict(torch.load(model_file, weights_only=True))
        model.eval()
        self.model = model
        img = torch.zeros((1, 3, 640, 640), device="cuda:0")  # warm up run
        model(img)
        self.image_pub = self.create_publisher(Image, '/segmentation_image', 30)
        self.subscription = self.create_subscription(Image,
            '/camera/camera/color/image_raw',
            self.image_callback,
            30
        )
        self.bridge = CvBridge()

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.detect_lanes(frame)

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

    def detect_lanes(self, frame):
        original_h, original_w = frame.shape[:2]
        img = cv2.resize(frame, (640, 640))
        img_rgb=cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img_tensor = torch.from_numpy(img_rgb).permute(2, 0, 1).unsqueeze(0).contiguous()  # [1, 3, H, W]
        img_tensor = img_tensor.cuda().float() / 255.0

        with torch.no_grad():
            da_seg_out,ll_seg_out = self.model(img_tensor)
        
        da_seg_mask = F.interpolate(da_seg_out, size=(original_h, original_w), mode='bilinear', align_corners=False)
        ll_seg_mask = F.interpolate(ll_seg_out, size=(original_h, original_w), mode='bilinear', align_corners=False)

        _, da_seg_mask = torch.max(da_seg_mask, 1)
        _, ll_seg_mask = torch.max(ll_seg_mask, 1)

        # Convert to numpy
        da_seg_mask = da_seg_mask.squeeze().cpu().numpy().astype(np.uint8)
        ll_seg_mask = ll_seg_mask.squeeze().cpu().numpy().astype(np.uint8)

        # kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        # da_seg_mask = cv2.morphologyEx(da_seg_mask, cv2.MORPH_CLOSE, kernel)
        # ll_seg_mask = cv2.morphologyEx(ll_seg_mask, cv2.MORPH_CLOSE, kernel)

        ellipse_mask = np.ones((720, 1280), dtype=np.uint8) * 255
        center = (700, 719)
        axes = (579, 64)  # half-width and half-height of ellipse
        angle = 0
        startAngle = 180
        endAngle = 360

        # Draw filled black half-ellipse to mask the hood region (bottom region that captured the car front)
        cv2.ellipse(ellipse_mask, center, axes, angle, startAngle, endAngle, 0, thickness=-1)

        bottom_mask = np.zeros((720, 1280), dtype=np.uint8)
        start_row = int(720 * 0.6)
        bottom_mask[start_row:, :] = 255
        hood_mask = cv2.bitwise_and(ellipse_mask, bottom_mask)

        da_seg_mask_clean = (da_seg_mask * (hood_mask // 255)).astype(np.uint8)
        ll_seg_mask_clean = (ll_seg_mask * (hood_mask // 255)).astype(np.uint8)

        # Find contours of connected regions
        contours, _ = cv2.findContours(da_seg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        da_seg_mask_clean = np.zeros_like(da_seg_mask)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area >= 300:
                cv2.drawContours(da_seg_mask_clean, [cnt], -1, color=1, thickness=-1)  # Fill the contour
        
        contours, _ = cv2.findContours(ll_seg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        ll_seg_mask_clean = np.zeros_like(ll_seg_mask)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area >= 300:
                cv2.drawContours(ll_seg_mask_clean, [cnt], -1, color=1, thickness=-1)  # Fill the contour

        img_vis = self.show_seg_result(frame, (da_seg_mask_clean, ll_seg_mask_clean))

        img_msg = self.bridge.cv2_to_imgmsg(img_vis, encoding='bgr8')
        self.image_pub.publish(img_msg)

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
