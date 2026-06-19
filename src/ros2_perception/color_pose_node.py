"""Publish 3D poses for colored OpenX blocks from RGB-D camera data."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import struct


class ColorPoseNode(Node):
    def __init__(self):
        super().__init__("color_pose_node")

        self.bridge = CvBridge()
        self.rgb = None
        self.cloud = None
        self.xyz_offsets = None

        # LAB limits were tuned for the project lighting and block colors.
        self.colors = {
            "red":    ((0, 148, 132),   (120, 187, 172)),
            "green":  ((0, 81, 116),    (210, 121, 148)),
            "yellow": ((70, 97, 158),   (255, 130, 195)),
            "blue":   ((0, 119, 76),    (130, 154, 118))
        }

        self.pose_pubs = {
            "red": self.create_publisher(PoseStamped, "/openx/color/red/pose", 10),
            "green": self.create_publisher(PoseStamped, "/openx/color/green/pose", 10),
            "yellow": self.create_publisher(PoseStamped, "/openx/color/yellow/pose", 10),
            "blue": self.create_publisher(PoseStamped, "/openx/color/blue/pose", 10)
        }

        self.min_area = 300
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
        """Use a small neighborhood median to reduce depth noise."""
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

    def publish_pose(self, name, X, Y, Z):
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

        self.pose_pubs[name].publish(msg)

    def run(self):
        kernel = np.ones((5, 5), np.uint8)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            if self.rgb is None or self.cloud is None or self.xyz_offsets is None:
                continue

            frame = self.rgb.copy()
            lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)

            for name, limits in self.colors.items():
                low, high = limits

                mask = cv2.inRange(
                    lab,
                    np.array(low, dtype=np.uint8),
                    np.array(high, dtype=np.uint8)
                )

                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

                # Keep the largest compact blob for each color class.
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                best = None
                best_area = 0

                for c in contours:
                    area = cv2.contourArea(c)

                    if area < self.min_area:
                        continue

                    x, y, w, h = cv2.boundingRect(c)

                    if w * h <= 0:
                        continue

                    fill_ratio = area / (w * h)

                    if fill_ratio < 0.30:
                        continue

                    if area > best_area:
                        best_area = area
                        best = c

                if best is None:
                    continue

                M = cv2.moments(best)

                if M["m00"] == 0:
                    continue

                u = int(M["m10"] / M["m00"])
                v = int(M["m01"] / M["m00"])

                pose = self.get_pose_from_cloud(u, v)

                if pose is None:
                    continue

                X, Y, Z = pose
                self.publish_pose(name, X, Y, Z)

                x, y, w, h = cv2.boundingRect(best)

                cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 255), 2)

                cv2.putText(frame, name, (x, max(20, y-30)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 255, 255), 2)

                cv2.putText(frame, f"X={X:.3f} Y={Y:.3f} Z={Z:.3f} m",
                            (x, max(40, y-8)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 2)

                cv2.putText(frame, f"topic=/openx/color/{name}/pose",
                            (x, y+h+18),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 2)

            cv2.imshow("Color Pose Node", frame)

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break


def main():
    rclpy.init()
    node = ColorPoseNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
