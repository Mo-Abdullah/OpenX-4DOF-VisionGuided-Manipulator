"""Publish 3D poses for selected YOLO detections from RGB-D camera data."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
import struct
from pathlib import Path


class YoloPoseNode(Node):
    def __init__(self):
        super().__init__("yolo_pose_node")

        self.bridge = CvBridge()
        self.rgb = None
        self.cloud = None
        self.xyz_offsets = None

        # The repository keeps the lightweight YOLO model under models/.
        model_path = Path(__file__).resolve().parents[2] / "models" / "yolov8n.pt"
        self.model = YOLO(str(model_path))

        self.targets = {
            "bottle": "bottle",
            "cup": "cup",
            "cell phone": "mobile_phone"
        }

        self.pose_pubs = {
            "bottle": self.create_publisher(PoseStamped, "/openx/yolo/bottle/pose", 10),
            "cup": self.create_publisher(PoseStamped, "/openx/yolo/cup/pose", 10),
            "mobile_phone": self.create_publisher(PoseStamped, "/openx/yolo/mobile_phone/pose", 10)
        }

        self.conf_thres = 0.45
        self.min_z = 0.05
        self.max_z = 2.0

        self.create_subscription(Image, "/oak/rgb/image_raw", self.rgb_cb, 10)
        self.create_subscription(PointCloud2, "/oak/rgbd/points", self.cloud_cb, 10)

    def rgb_cb(self, msg):
        self.rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def cloud_cb(self, msg):
        self.cloud = msg

        offsets = {}
        for field in msg.fields:
            offsets[field.name] = field.offset

        if "x" in offsets and "y" in offsets and "z" in offsets:
            self.xyz_offsets = offsets

    def read_xyz(self, u, v):
        """Read one XYZ point from the organized PointCloud2 image grid."""
        if self.cloud is None or self.xyz_offsets is None:
            return None

        if u < 0 or v < 0 or u >= self.cloud.width or v >= self.cloud.height:
            return None

        index = v * self.cloud.row_step + u * self.cloud.point_step

        x = struct.unpack_from("f", self.cloud.data, index + self.xyz_offsets["x"])[0]
        y = struct.unpack_from("f", self.cloud.data, index + self.xyz_offsets["y"])[0]
        z = struct.unpack_from("f", self.cloud.data, index + self.xyz_offsets["z"])[0]

        if not np.isfinite(x) or not np.isfinite(y) or not np.isfinite(z):
            return None

        if z < self.min_z or z > self.max_z:
            return None

        return x, y, z

    def get_pose_from_cloud(self, u, v):
        """Estimate a stable object center from nearby valid depth points."""
        points = []
        r = 8

        for yy in range(v - r, v + r + 1):
            for xx in range(u - r, u + r + 1):
                p = self.read_xyz(xx, yy)
                if p is not None:
                    points.append(p)

        if len(points) < 10:
            return None

        points = np.array(points, dtype=np.float32)

        X = float(np.median(points[:, 0]))
        Y = float(np.median(points[:, 1]))
        Z = float(np.median(points[:, 2]))

        return X, Y, Z

    def publish_pose(self, label, X, Y, Z):
        """Publish a position-only object pose in the camera optical frame."""
        msg = PoseStamped()

        msg.header.stamp = self.get_clock().now().to_msg()

        if self.cloud is not None and self.cloud.header.frame_id:
            msg.header.frame_id = self.cloud.header.frame_id
        else:
            msg.header.frame_id = "oak_rgb_camera_optical_frame"

        msg.pose.position.x = float(X)
        msg.pose.position.y = float(Y)
        msg.pose.position.z = float(Z)

        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.0
        msg.pose.orientation.w = 1.0

        self.pose_pubs[label].publish(msg)

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            if self.rgb is None or self.cloud is None or self.xyz_offsets is None:
                continue

            frame = self.rgb.copy()

            results = self.model(frame, verbose=False, conf=self.conf_thres)[0]

            for box in results.boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                class_name = self.model.names[cls_id]

                if class_name not in self.targets:
                    continue

                label = self.targets[class_name]

                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)

                u = int((x1 + x2) / 2)
                v = int((y1 + y2) / 2)

                pose = self.get_pose_from_cloud(u, v)

                if pose is None:
                    continue

                X, Y, Z = pose

                self.publish_pose(label, X, Y, Z)

                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 255), 2)

                cv2.putText(frame, f"{label} {conf:.2f}",
                            (x1, max(25, y1 - 35)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 255, 255), 2)

                cv2.putText(frame, f"X={X:.3f} Y={Y:.3f} Z={Z:.3f} m",
                            (x1, max(45, y1 - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 2)

                cv2.putText(frame, f"topic=/openx/yolo/{label}/pose",
                            (x1, y2 + 18),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 2)

            cv2.imshow("YOLO Pose Node", frame)

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break


def main():
    rclpy.init()
    node = YoloPoseNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
