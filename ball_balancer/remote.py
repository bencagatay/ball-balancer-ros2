"""Keyboard remote for the live demo."""
import random
import time

import rclpy
from ros_gz_interfaces.msg import Entity, EntityWrench
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String

MENU = """
  1  keep the ball in the center
  2  circle
  3  figure eight
  4  push the ball
  r  put the ball back on the plate
  q  quit
"""
BALL_MASS, STEP = 0.05, 0.001      # kg, simulation step (s)


def push_message(vx, vy):
    """A force that lasts one simulation step and changes the ball speed by (vx, vy) m/s."""
    m = EntityWrench()
    m.entity.name, m.entity.type = "ball::ball", Entity.LINK
    m.wrench.force.x = BALL_MASS * vx / STEP
    m.wrench.force.y = BALL_MASS * vy / STEP
    return m


def reset_request(x=0.0, y=0.0):
    r = SetEntityPose.Request()
    r.entity.name, r.entity.type = "ball", Entity.MODEL
    r.pose.position.x, r.pose.position.y, r.pose.position.z = x, y, 0.36
    r.pose.orientation.w = 1.0
    return r


def main():
    rclpy.init()
    node = rclpy.create_node("remote")
    mode = node.create_publisher(String, "/mode", 10)
    push = node.create_publisher(EntityWrench, "/ball/push", 10)
    reset = node.create_client(SetEntityPose, "/world/balancer/set_pose")
    time.sleep(1.0)
    print(MENU)
    try:
        while True:
            key = input("> ").strip().lower()
            if key in ("1", "2", "3"):
                mode.publish(String(data={"1": "center", "2": "circle", "3": "eight"}[key]))
            elif key == "4":
                push.publish(push_message(random.choice((-0.4, 0.4)), random.choice((-0.3, 0.3))))
            elif key == "r":
                if reset.wait_for_service(timeout_sec=2.0):
                    rclpy.spin_until_future_complete(node, reset.call_async(reset_request()), timeout_sec=2.0)
            elif key == "q":
                break
            elif key:
                print(MENU)
    except (KeyboardInterrupt, EOFError):
        pass


if __name__ == "__main__":
    main()
