"""Controller node: tilts the plate so that the ball follows the target.

Model (solid ball rolling without slipping, small angles):
    x'' =  K * pitch        y'' = -K * roll        K = (5/7) g
PID with feedforward, the same law on both axes:
    wanted acceleration = target'' + kp*e + ki*integral(e) + kd*e'
    tilt angle          = wanted acceleration / K

Input : /ball/position (from vision), /mode ("center", "circle", "eight")
Output: /plate/roll, /plate/pitch (rad), /ball/target
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import Float64, String

K = 5.0 / 7.0 * 9.81          # m/s^2 per rad
MAX_TILT = math.radians(12)   # tilt limit (rad)
MAX_RATE = 1.2                # tilt speed limit (rad/s); faster tilting throws the ball up
RADIUS = 0.12                 # size of the circle and the figure eight (m)


def target_at(mode, t, period):
    """Target position and acceleration (x, y, ax, ay) at time t."""
    w = 2 * math.pi / period
    if mode == "circle":
        x, y = RADIUS * math.cos(w * t), RADIUS * math.sin(w * t)
        return x, y, -w * w * x, -w * w * y
    if mode == "eight":
        x, y = RADIUS * 0.7 * math.sin(2 * w * t), RADIUS * 1.2 * math.sin(w * t)
        return x, y, -4 * w * w * x, -w * w * y
    return 0.0, 0.0, 0.0, 0.0


def target_velocity(mode, t, period):
    h = 1e-3
    a, b = target_at(mode, t + h, period), target_at(mode, t - h, period)
    return (a[0] - b[0]) / (2 * h), (a[1] - b[1]) / (2 * h)


class Axis:
    """PID for one axis. The ball speed is estimated with an alpha-beta filter."""

    ALPHA, BETA = 0.5, 0.12

    def __init__(self):
        self.p = None          # filtered position
        self.v = 0.0           # estimated speed
        self.integral = 0.0
        self.angle = 0.0       # last command

    def update(self, measured, dt, ref, ref_v, ref_a, kp, ki, kd):
        if self.p is None:
            self.p = measured
        predicted = self.p + self.v * dt
        residual = measured - predicted
        self.p = predicted + self.ALPHA * residual
        self.v += self.BETA * residual / dt

        error = ref - self.p
        wanted = ref_a + kp * error + ki * self.integral + kd * (ref_v - self.v)
        angle = wanted / K
        limited = max(-MAX_TILT, min(MAX_TILT, angle))
        if angle == limited and abs(error) < 0.03:    # anti-windup
            self.integral += error * dt
        step = MAX_RATE * dt
        self.angle += max(-step, min(step, limited - self.angle))
        return self.angle


class Controller(Node):
    def __init__(self):
        super().__init__("controller")
        # Pole placement: s^2 + kd s + kp with wn = 3 rad/s, zeta = 0.9; small ki on top
        self.declare_parameter("kp", 9.0)
        self.declare_parameter("ki", 3.0)
        self.declare_parameter("kd", 5.4)
        self.declare_parameter("period", 6.0)         # seconds per lap
        self.mode, self.t0, self.last = "center", 0.0, None
        self.x, self.y = Axis(), Axis()
        self.create_subscription(PointStamped, "/ball/position", self.on_ball, 10)
        self.create_subscription(String, "/mode", self.on_mode, 10)
        self.roll_pub = self.create_publisher(Float64, "/plate/roll", 10)
        self.pitch_pub = self.create_publisher(Float64, "/plate/pitch", 10)
        self.target_pub = self.create_publisher(PointStamped, "/ball/target", 10)
        self.frames = self.frames_before = 0
        self.create_timer(0.5, self.check_ball)

    def on_mode(self, msg):
        if msg.data in ("center", "circle", "eight"):
            self.mode, self.t0 = msg.data, self.last or 0.0
            self.get_logger().info("mode: " + msg.data)

    def check_ball(self):
        """If the camera has not seen the ball for 0.5 s, keep the plate flat."""
        if self.frames == self.frames_before:
            self.roll_pub.publish(Float64(data=0.0))
            self.pitch_pub.publish(Float64(data=0.0))
        self.frames_before = self.frames

    def on_ball(self, msg):
        self.frames += 1
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is None or not 0.0 < now - self.last < 0.5:
            self.last = now
            self.x, self.y = Axis(), Axis()
            return
        dt, self.last = now - self.last, now
        kp, ki, kd, period = (self.get_parameter(n).value for n in ("kp", "ki", "kd", "period"))

        t = now - self.t0
        rx, ry, ax, ay = target_at(self.mode, t, period)
        vx, vy = target_velocity(self.mode, t, period)
        pitch = self.x.update(msg.point.x, dt, rx, vx, ax, kp, ki, kd)
        roll = -self.y.update(msg.point.y, dt, ry, vy, ay, kp, ki, kd)

        self.pitch_pub.publish(Float64(data=pitch))
        self.roll_pub.publish(Float64(data=roll))
        out = PointStamped()
        out.header = msg.header
        out.point.x, out.point.y = rx, ry
        self.target_pub.publish(out)


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
