#!/usr/bin/env python3
import json
import math
import os
import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String


class VisionDetectorNode(Node):
    def __init__(self):
        super().__init__('vision_detector')

        model_path = os.path.expanduser('~/guide_robot_ws/models/yolo26n.onnx')
        self.img_size = 256
        self.hfov_rad = 1.518          # B-CAMS-IMX stock M12 lens (87 deg horizontal FoV)
        self.conf_thresh = 0.40        # Confidence threshold for person detections
        self.nms_iou_thresh = 0.45     # Overlap threshold for NMS box merging
        self.person_class_id = 0       # COCO class 0 = person

        self.bridge = CvBridge()
        self.sess = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        self.input_name = self.sess.get_inputs()[0].name
        self.get_logger().info(f'Loaded {model_path} on CPUExecutionProvider')

        self.create_subscription(Image, '/bcams/image', self.image_cb, qos_profile_sensor_data)
        self.pub_dets = self.create_publisher(String, '/detected_persons', 10)
        self.pub_vis = self.create_publisher(Image, '/bcams/detections_image', 10)

    def decode_persons(self, raw_out: np.ndarray):
        # Handle both [1, C, N] and [1, N, C] export layouts automatically
        pred = np.squeeze(raw_out, axis=0)
        if pred.ndim != 2:
            return []
        if pred.shape[0] < pred.shape[1]:
            pred = pred.T  # Now [N, 4 + num_classes]

        boxes_cxcywh = pred[:, :4]
        class_scores = pred[:, 4:]
        # If scores are raw logits outside [0, 1], apply sigmoid
        if class_scores.min() < 0.0 or class_scores.max() > 1.0:
            class_scores = 1.0 / (1.0 + np.exp(-np.clip(class_scores, -20, 20)))

        person_scores = class_scores[:, self.person_class_id]
        mask = person_scores >= self.conf_thresh
        if not np.any(mask):
            return []

        boxes = boxes_cxcywh[mask]
        scores = person_scores[mask]

        # Normalize box coordinates to [0, 1] regardless of whether export is pixel or normalized
        scale = float(self.img_size) if np.max(boxes[:, 2:4]) > 2.0 else 1.0
        cx = boxes[:, 0] / scale
        cy = boxes[:, 1] / scale
        w = boxes[:, 2] / scale
        h = boxes[:, 3] / scale

        # Convert to OpenCV NMS format [x1, y1, w, h] in pixels for clean deduplication
        x1 = (cx - w / 2.0) * self.img_size
        y1 = (cy - h / 2.0) * self.img_size
        bw = w * self.img_size
        bh = h * self.img_size
        cv_boxes = np.stack([x1, y1, bw, bh], axis=1).tolist()

        indices = cv2.dnn.NMSBoxes(cv_boxes, scores.tolist(), self.conf_thresh, self.nms_iou_thresh)
        results = []
        if len(indices) > 0:
            for idx in np.array(indices).flatten():
                u_norm = float(np.clip(cx[idx], 0.0, 1.0))
                # Left side of image = +angle (ROS +Y), right side = -angle (ROS -Y)
                bearing_rad = (0.5 - u_norm) * self.hfov_rad
                results.append({
                    'u_norm': round(u_norm, 4),
                    'v_norm': round(float(np.clip(cy[idx], 0.0, 1.0)), 4),
                    'w_norm': round(float(np.clip(w[idx], 0.0, 1.0)), 4),
                    'h_norm': round(float(np.clip(h[idx], 0.0, 1.0)), 4),
                    'bearing_rad': round(bearing_rad, 4),
                    'conf': round(float(scores[idx]), 3),
                })
        return results

    def image_cb(self, msg: Image):
        # Gazebo /bcams/image is RGB8; convert and resize to locked 3x256x256 float CHW contract
        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        resized = cv2.resize(rgb, (self.img_size, self.img_size), interpolation=cv2.INTER_NEAREST)
        tensor = (resized.astype(np.float32) / 255.0).transpose(2, 0, 1)[None, :, :, :]

        raw_out = self.sess.run(None, {self.input_name: tensor})[0]
        persons = self.decode_persons(raw_out)

        # Publish lightweight JSON detection list for guide_fsm.py
        out_msg = String()
        out_msg.data = json.dumps(persons)
        self.pub_dets.publish(out_msg)

        # Draw boxes on a copy for RViz2 visual verification
        h_img, w_img = rgb.shape[:2]
        vis = rgb.copy()
        for p in persons:
            x1 = int((p['u_norm'] - p['w_norm'] / 2.0) * w_img)
            y1 = int((p['v_norm'] - p['h_norm'] / 2.0) * h_img)
            x2 = int((p['u_norm'] + p['w_norm'] / 2.0) * w_img)
            y2 = int((p['v_norm'] + p['h_norm'] / 2.0) * h_img)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f"person {p['conf']:.2f} ({math.degrees(p['bearing_rad']):+.0f}deg)"
            cv2.putText(vis, label, (max(0, x1), max(15, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        vis_msg = self.bridge.cv2_to_imgmsg(vis, encoding='rgb8')
        vis_msg.header = msg.header
        self.pub_vis.publish(vis_msg)


def main():
    rclpy.init()
    node = VisionDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
