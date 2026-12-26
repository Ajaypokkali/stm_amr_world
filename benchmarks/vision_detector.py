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
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String


class VisionDetectorNode(Node):
    def __init__(self):
        super().__init__('vision_detector')

        model_path = os.path.expanduser('~/guide_robot_ws/models/yolo26n.onnx')
        self.img_size = 256
        self.hfov_rad = 1.518          # B-CAMS-IMX stock M12 lens (87 deg horizontal FoV)
        self.cam_height_m = 0.28       # Camera optical center height above ground (tune to URDF)
        self.cam_pitch_rad = 0.0       # Downward tilt in radians (0 = level)
        self.conf_thresh = 0.40
        self.nms_iou_thresh = 0.45
        self.person_class_id = 0

        # Virtual scan parameters (5-deg spacing across 87-deg FoV, matching VFH-lite)
        self.scan_min_range = 0.25
        self.scan_max_range = 4.00
        self.n_rays = 19
        self.rng = np.random.default_rng(42)

        self.bridge = CvBridge()
        self.sess = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        self.input_name = self.sess.get_inputs()[0].name
        self.get_logger().info(f'Loaded {model_path} + Noisy Floor-Vision -> /vision_scan')

        self.create_subscription(Image, '/bcams/image', self.image_cb, qos_profile_sensor_data)
        self.pub_dets = self.create_publisher(String, '/detected_persons', 10)
        self.pub_scan = self.create_publisher(LaserScan, '/vision_scan', 10)
        self.pub_vis = self.create_publisher(Image, '/bcams/detections_image', 10)

    def _row_to_ground_range(self, v_px: float, u_px: float, w_img: int, h_img: int) -> float:
        fx = (w_img * 0.5) / math.tan(self.hfov_rad * 0.5)
        fy = fx
        cx, cy = w_img * 0.5, h_img * 0.5
        if v_px <= cy + 2.0:
            return self.scan_max_range
        alpha_v = math.atan2(v_px - cy, fy)
        theta = self.cam_pitch_rad + alpha_v
        if theta <= 0.03:
            return self.scan_max_range
        x_fwd = self.cam_height_m / math.tan(theta)
        bearing = math.atan2(cx - u_px, fx)
        r = x_fwd / max(math.cos(bearing), 0.35)
        return float(np.clip(r, self.scan_min_range, self.scan_max_range))

    def _compute_floor_scan(self, rgb: np.ndarray, msg_header):
        h_img, w_img = rgb.shape[:2]
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)

        # Corridor floor mask (neutral light beige/gray: low saturation, mid-high value)
        floor_mask = (hsv[:, :, 1] < 48) & (hsv[:, :, 2] > 115) & (hsv[:, :, 2] < 245)
        # Strong horizontal edges catch beige-wall / baseboard seams
        grad_y = np.abs(cv2.Sobel(gray, cv2.CV_16S, 0, 1, ksize=3))
        edge_mask = grad_y > 42
        traversable = (floor_mask & (~edge_mask)).astype(np.uint8) * 255
        kernel = np.ones((3, 3), np.uint8)
        traversable = cv2.morphologyEx(traversable, cv2.MORPH_OPEN, kernel)

        # Sample 19 rays from right (-hfov/2) to left (+hfov/2) per ROS LaserScan convention
        angle_min = -self.hfov_rad * 0.5
        angle_max = self.hfov_rad * 0.5
        angle_inc = (angle_max - angle_min) / (self.n_rays - 1)
        fx = (w_img * 0.5) / math.tan(self.hfov_rad * 0.5)
        cx, cy = w_img * 0.5, h_img * 0.5

        ranges = []
        boundary_pts = []
        horizon_row = int(cy) + 2

        for i in range(self.n_rays):
            ang = angle_min + i * angle_inc
            # ROS +angle is left (smaller u), -angle is right (larger u)
            u = int(np.clip(round(cx - fx * math.tan(ang)), 2, w_img - 3))
            col = traversable[:, u - 1:u + 2].mean(axis=1) > 127

            # Walk upward from bottom of image; require 4 consecutive non-floor pixels to stop
            bad_streak = 0
            hit_row = horizon_row
            for v in range(h_img - 2, horizon_row, -1):
                if not col[v]:
                    bad_streak += 1
                    if bad_streak >= 4:
                        hit_row = v + 3
                        break
                else:
                    bad_streak = 0

            # Inject realistic STM32N6 INT8 segmentation noise (jitter + dropouts + far error)
            if self.rng.random() < 0.05:
                ranges.append(float('inf'))
                continue

            noisy_row = float(np.clip(hit_row + self.rng.normal(0.0, 2.5), horizon_row, h_img - 1))
            r = self._row_to_ground_range(noisy_row, float(u), w_img, h_img)
            if r > 2.5:
                r = float(np.clip(r * (1.0 + self.rng.normal(0.0, 0.12)), self.scan_min_range, self.scan_max_range))
            ranges.append(r)
            boundary_pts.append((u, int(noisy_row)))

        scan = LaserScan()
        scan.header = msg_header
        scan.header.frame_id = 'base_link'
        scan.angle_min = angle_min
        scan.angle_max = angle_max
        scan.angle_increment = angle_inc
        scan.range_min = self.scan_min_range
        scan.range_max = self.scan_max_range
        scan.ranges = ranges
        return scan, boundary_pts

    def decode_persons(self, raw_out: np.ndarray, w_img: int, h_img: int):
        pred = np.squeeze(raw_out, axis=0)
        if pred.ndim != 2:
            return []
        if pred.shape[0] < pred.shape[1]:
            pred = pred.T

        boxes_cxcywh = pred[:, :4]
        class_scores = pred[:, 4:]
        if class_scores.min() < 0.0 or class_scores.max() > 1.0:
            class_scores = 1.0 / (1.0 + np.exp(-np.clip(class_scores, -20, 20)))

        person_scores = class_scores[:, self.person_class_id]
        mask = person_scores >= self.conf_thresh
        if not np.any(mask):
            return []

        boxes = boxes_cxcywh[mask]
        scores = person_scores[mask]
        scale = float(self.img_size) if np.max(boxes[:, 2:4]) > 2.0 else 1.0
        cx = boxes[:, 0] / scale
        cy = boxes[:, 1] / scale
        w = boxes[:, 2] / scale
        h = boxes[:, 3] / scale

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
                v_norm = float(np.clip(cy[idx], 0.0, 1.0))
                w_norm = float(np.clip(w[idx], 0.0, 1.0))
                h_norm = float(np.clip(h[idx], 0.0, 1.0))
                bearing_rad = (0.5 - u_norm) * self.hfov_rad

                # Ground-plane distance from foot pixel (y2) if feet are visible, else height proxy
                y2_norm = float(np.clip(v_norm + h_norm * 0.5, 0.0, 1.0))
                if y2_norm < 0.96:
                    dist_m = self._row_to_ground_range(y2_norm * h_img, u_norm * w_img, w_img, h_img)
                else:
                    dist_m = float(np.clip(0.85 / max(h_norm, 0.15), 0.35, 6.0))

                results.append({
                    'u_norm': round(u_norm, 4),
                    'v_norm': round(v_norm, 4),
                    'w_norm': round(w_norm, 4),
                    'h_norm': round(h_norm, 4),
                    'bearing_rad': round(bearing_rad, 4),
                    'bearing': round(bearing_rad, 4),
                    'dist': round(dist_m, 2),
                    'conf': round(float(scores[idx]), 3),
                })
        return results

    def image_cb(self, msg: Image):
        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        h_img, w_img = rgb.shape[:2]

        resized = cv2.resize(rgb, (self.img_size, self.img_size), interpolation=cv2.INTER_NEAREST)
        tensor = (resized.astype(np.float32) / 255.0).transpose(2, 0, 1)[None, :, :, :]
        raw_out = self.sess.run(None, {self.input_name: tensor})[0]
        persons = self.decode_persons(raw_out, w_img, h_img)

        scan_msg, boundary_pts = self._compute_floor_scan(rgb, msg.header)
        self.pub_scan.publish(scan_msg)

        out_msg = String()
        out_msg.data = json.dumps(persons)
        self.pub_dets.publish(out_msg)

        vis = rgb.copy()
        for j in range(len(boundary_pts) - 1):
            cv2.line(vis, boundary_pts[j], boundary_pts[j + 1], (0, 220, 255), 2)
        for p in persons:
            x1 = int((p['u_norm'] - p['w_norm'] / 2.0) * w_img)
            y1 = int((p['v_norm'] - p['h_norm'] / 2.0) * h_img)
            x2 = int((p['u_norm'] + p['w_norm'] / 2.0) * w_img)
            y2 = int((p['v_norm'] + p['h_norm'] / 2.0) * h_img)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f"person {p['dist']:.1f}m ({math.degrees(p['bearing_rad']):+.0f}deg)"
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
