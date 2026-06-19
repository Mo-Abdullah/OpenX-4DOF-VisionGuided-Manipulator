"""Interactive LAB threshold tuning tool for the color pose detector."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


class LABClickSlider(Node):
    def __init__(self):
        super().__init__("lab_click_slider")

        self.bridge = CvBridge()
        self.frame = None

        self.create_subscription(Image, "/oak/rgb/image_raw", self.rgb_cb, 10)

        cv2.namedWindow("RGB")
        cv2.namedWindow("Mask")
        cv2.namedWindow("Masked Result")
        cv2.namedWindow("LAB Controls")

        cv2.setMouseCallback("RGB", self.mouse_cb)

        cv2.createTrackbar("L low", "LAB Controls", 0, 255, lambda x: None)
        cv2.createTrackbar("L high", "LAB Controls", 255, 255, lambda x: None)
        cv2.createTrackbar("A low", "LAB Controls", 0, 255, lambda x: None)
        cv2.createTrackbar("A high", "LAB Controls", 255, 255, lambda x: None)
        cv2.createTrackbar("B low", "LAB Controls", 0, 255, lambda x: None)
        cv2.createTrackbar("B high", "LAB Controls", 255, 255, lambda x: None)
        cv2.createTrackbar("Min area", "LAB Controls", 100, 5000, lambda x: None)

    def rgb_cb(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def set_trackbar(self, name, value):
        cv2.setTrackbarPos(name, "LAB Controls", int(value))

    def mouse_cb(self, event, x, y, flags, param):
        """Click an object to initialize threshold sliders from local pixels."""
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        if self.frame is None:
            return

        lab = cv2.cvtColor(self.frame, cv2.COLOR_BGR2LAB)

        h, w = lab.shape[:2]
        r = 12

        x1 = max(0, x-r)
        x2 = min(w, x+r+1)
        y1 = max(0, y-r)
        y2 = min(h, y+r+1)

        patch = lab[y1:y2, x1:x2]

        L = patch[:, :, 0].reshape(-1)
        A = patch[:, :, 1].reshape(-1)
        B = patch[:, :, 2].reshape(-1)

        l_low = max(0, int(np.percentile(L, 5) - 40))
        l_high = min(255, int(np.percentile(L, 95) + 40))

        a_low = max(0, int(np.percentile(A, 5) - 15))
        a_high = min(255, int(np.percentile(A, 95) + 15))

        b_low = max(0, int(np.percentile(B, 5) - 15))
        b_high = min(255, int(np.percentile(B, 95) + 15))

        self.set_trackbar("L low", l_low)
        self.set_trackbar("L high", l_high)
        self.set_trackbar("A low", a_low)
        self.set_trackbar("A high", a_high)
        self.set_trackbar("B low", b_low)
        self.set_trackbar("B high", b_high)

        print("")
        print("Auto LAB from click:")
        print(f"L low  = {l_low}")
        print(f"L high = {l_high}")
        print(f"A low  = {a_low}")
        print(f"A high = {a_high}")
        print(f"B low  = {b_low}")
        print(f"B high = {b_high}")

    def make_mask(self, lab):
        """Build the current LAB mask from OpenCV trackbar values."""
        l_low = cv2.getTrackbarPos("L low", "LAB Controls")
        l_high = cv2.getTrackbarPos("L high", "LAB Controls")
        a_low = cv2.getTrackbarPos("A low", "LAB Controls")
        a_high = cv2.getTrackbarPos("A high", "LAB Controls")
        b_low = cv2.getTrackbarPos("B low", "LAB Controls")
        b_high = cv2.getTrackbarPos("B high", "LAB Controls")

        low = np.array([l_low, a_low, b_low])
        high = np.array([l_high, a_high, b_high])

        return cv2.inRange(lab, low, high)

    def run(self):
        kernel = np.ones((5, 5), np.uint8)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            if self.frame is None:
                continue

            frame = self.frame.copy()
            lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)

            mask = self.make_mask(lab)

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            min_area = cv2.getTrackbarPos("Min area", "LAB Controls")

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            clean_mask = np.zeros_like(mask)

            for c in contours:
                area = cv2.contourArea(c)

                if area < min_area:
                    continue

                cv2.drawContours(clean_mask, [c], -1, 255, -1)

                x, y, w, h = cv2.boundingRect(c)
                cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 255), 2)

            masked = cv2.bitwise_and(self.frame, self.frame, mask=clean_mask)

            cv2.putText(frame, "Click object | tune sliders | p print | q quit",
                        (20, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (255, 255, 255), 2)

            cv2.imshow("RGB", frame)
            cv2.imshow("Mask", clean_mask)
            cv2.imshow("Masked Result", masked)

            key = cv2.waitKey(1) & 0xFF

            if key == ord("p"):
                print("")
                print("Final LAB:")
                print(f"L_low  = {cv2.getTrackbarPos('L low', 'LAB Controls')}")
                print(f"L_high = {cv2.getTrackbarPos('L high', 'LAB Controls')}")
                print(f"A_low  = {cv2.getTrackbarPos('A low', 'LAB Controls')}")
                print(f"A_high = {cv2.getTrackbarPos('A high', 'LAB Controls')}")
                print(f"B_low  = {cv2.getTrackbarPos('B low', 'LAB Controls')}")
                print(f"B_high = {cv2.getTrackbarPos('B high', 'LAB Controls')}")
                print(f"Min area = {cv2.getTrackbarPos('Min area', 'LAB Controls')}")

            if key == ord("q"):
                break


def main():
    rclpy.init()
    node = LABClickSlider()
    node.run()
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
