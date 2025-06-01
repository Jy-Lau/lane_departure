import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from custom_msg.msg import LaneInfo
import cv2
from cv_bridge import CvBridge
import numpy as np
import torch
import os


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')

        self.subscription = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.image_callback,
            10
        )
        self.lane_image_publisher = self.create_publisher(Image, '/lane_image', 10)
        self.lane_info_publisher = self.create_publisher(LaneInfo, '/lane_info', 10)

        self.bridge = CvBridge()
        self.get_logger().info("Lane detection node with YOLOv5 started.")

        # === Load trained YOLOv5 segmentation model ===
        weights_path = '/home/swaroop/ros2_ws/src/lane_detection-main 1/lane_detection-main/lane_detection/src/lane_detection/resource/best.pt'
        device = torch.device('cpu')  # Use 'cuda' if GPU is available

        from yolov5.models.yolo import Model
        model_cfg_path = '/home/swaroop/ros2_ws/src/lane_detection-main 1/lane_detection-main/lane_detection/src/lane_detection/yolov5/models/segment/yolov5s-seg.yaml'
        self.model = Model(cfg=model_cfg_path, ch=3, nc=1)  # nc=1 for single-class (lane_lines)
        state_dict = torch.load(weights_path, map_location=device)['model'].float().state_dict()
        self.model.load_state_dict(state_dict)
        self.model.eval()
        self.model.to(device)
        self.imgsz = 412
        self.device = device

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        lanes, lane_info = self.detect_lanes(frame)

        lane_image_msg = self.bridge.cv2_to_imgmsg(lanes, encoding='bgr8')
        self.lane_image_publisher.publish(lane_image_msg)
        self.lane_info_publisher.publish(lane_info)

        cv2.imshow("Lane Detection", lanes)
        cv2.waitKey(1)

    def detect_lanes(self, frame):
        original_shape = frame.shape[:2]
        img = cv2.resize(frame, (self.imgsz, self.imgsz))
        img = img[:, :, ::-1]  # BGR to RGB
        img = np.ascontiguousarray(img)

        # Define region of interest (ROI) mask: lower 40 percent of the image
        roi_mask = np.zeros(original_shape, dtype=np.uint8)
        roi_mask[int(original_shape[0] * 0.6):, :] = 1  # Only keep lower 40 percent

        img_tensor = torch.from_numpy(img).to(self.device).permute(2, 0, 1).float() / 255.0
        img_tensor = img_tensor.unsqueeze(0)

        with torch.no_grad():
            pred, out, _ = self.model(img_tensor)

        if out is not None and len(pred):
            proto = out[0]           # shape [32, H, W]
            pred = pred[0]           # shape [num_boxes, 6+32]

            if pred.shape[0] > 0:
                # Use the mask with the highest confidence
                best_idx = pred[:, 4].argmax()
                masks_in = pred[:, 6:] @ proto.reshape(proto.shape[0], -1)  # [n, H*W]
                masks_in = masks_in.sigmoid().reshape(-1, proto.shape[1], proto.shape[2])  # [n, H, W]

                mask = masks_in[best_idx].cpu().numpy()
                mask_resized = cv2.resize(mask, (original_shape[1], original_shape[0]))
                mask_binary = (mask_resized > 0.8).astype(np.uint8) * 255  # Higher threshold
                # Apply ROI mask
                mask_binary = cv2.bitwise_and(mask_binary, mask_binary, mask=roi_mask)
            else:
                mask_binary = np.zeros(original_shape, dtype=np.uint8)
        else:
            mask_binary = np.zeros(original_shape, dtype=np.uint8)

        mask_colored = np.zeros_like(frame)
        mask_colored[:, :, 2] = mask_binary  # Set red channel
        combined = cv2.addWeighted(frame, 0.8, mask_colored, 0.5, 0)

        lane_info = LaneInfo()
        lane_info.lane_markings = []  # You can add coordinates if needed
        lane_info.lane_type = 'segmented'
        lane_info.lane_confidence = 1.0 if np.any(mask_binary) else 0.0
        lane_info.lane_angle = 0.0
        lane_info.curvature_radius = 0.0

        return combined, lane_info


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

