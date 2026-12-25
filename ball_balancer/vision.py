"""Vision node: finds the orange ball in the camera image and gives its position in metres.

Input : /camera/image   (sensor_msgs/Image)
Output: /ball/position  (geometry_msgs/PointStamped, plate frame, metres)
        /camera/annotated (image with the ball, its trail and the target drawn on it)
"""
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

CAMERA_HEIGHT = 1.10          # camera above the ground (m)
BALL_HEIGHT = 0.325           # ball centre above the ground when the plate is flat (m)
FOV = 0.80                    # horizontal field of view (rad)
HSV_LOW = (5, 150, 60)        # orange, lower limit (hue, saturation, value)
HSV_HIGH = (22, 255, 255)     # orange, upper limit
MIN_AREA = 40                 # smaller blobs are noise (pixels)


def find_ball(rgb):
    """Return the ball centre (u, v) in pixels, or None if there is no ball."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, HSV_LOW, HSV_HIGH)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(biggest) < MIN_AREA:
        return None
    (u, v), _ = cv2.minEnclosingCircle(biggest)
    return u, v


def metres_per_pixel(width):
    """Pinhole camera: one pixel at the ball's height is this many metres."""
    focal = (width / 2) / math.tan(FOV / 2)
    return (CAMERA_HEIGHT - BALL_HEIGHT) / focal


class Vision(Node):
    def __init__(self):
        super().__init__("vision")
        self.trail = deque(maxlen=90)
        self.target = None
        self.count = 0
        self.create_subscription(Image, "/camera/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointStamped, "/ball/target", self.on_target, 10)
        self.position_pub = self.create_publisher(PointStamped, "/ball/position", 10)
        self.image_pub = self.create_publisher(Image, "/camera/annotated", 10)

    def on_target(self, msg):
        self.target = (msg.point.x, msg.point.y)

    def on_image(self, msg):
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        rgb = rgb[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        scale = metres_per_pixel(msg.width)
        cu, cv = (msg.width - 1) / 2, (msg.height - 1) / 2

        ball = find_ball(rgb)
        if ball is not None:
            out = PointStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = "plate"
            out.point.x = (cv - ball[1]) * scale      # image up   = +x
            out.point.y = (cu - ball[0]) * scale      # image left = +y
            self.position_pub.publish(out)
            self.trail.append((int(ball[0]), int(ball[1])))

        self.count += 1
        if self.count % 3 == 0:                       # 20 Hz is enough for the screen
            self.draw(rgb.copy(), msg, ball, scale, cu, cv)

    def draw(self, view, msg, ball, scale, cu, cv):
        if len(self.trail) > 1:
            cv2.polylines(view, [np.array(self.trail, np.int32)], False, (90, 200, 255), 1, cv2.LINE_AA)
        if self.target is not None:
            u, v = int(cu - self.target[1] / scale), int(cv - self.target[0] / scale)
            cv2.drawMarker(view, (u, v), (0, 255, 120), cv2.MARKER_CROSS, 18, 2)
        if ball is not None:
            cv2.circle(view, (int(ball[0]), int(ball[1])), 13, (255, 255, 255), 1, cv2.LINE_AA)
        out = Image()
        out.header = msg.header
        out.height, out.width, out.encoding = msg.height, msg.width, "rgb8"
        out.step = msg.width * 3
        out.data = view.tobytes()
        self.image_pub.publish(out)


def main():
    rclpy.init()
    node = Vision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
