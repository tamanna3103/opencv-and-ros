#!/usr/bin/env python3

#Write your implementation

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Eight(Node):
    def __init__(self):
        super().__init__("task3a")

        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)

        self.t = 0.0
        self.dt = 0.05

        self.speed = 1.5
        self.turn = 1.0

        self.one_circle = 2.0 * math.pi / self.turn
        self.full_time = 2.0 * self.one_circle

        self.timer = self.create_timer(self.dt, self.run)

    def run(self):
        vel = Twist()

        if self.t < self.full_time:
            vel.linear.x = self.speed

            if self.t < self.one_circle:
                vel.angular.z = self.turn
            else:
                vel.angular.z = -self.turn

            self.pub.publish(vel)
            self.t = self.t + self.dt
        else:
            self.pub.publish(vel)
            self.get_logger().info("Infinity path completed")
            self.destroy_timer(self.timer)


def main(args=None):
    rclpy.init(args=args)

    obj = Eight()
    rclpy.spin(obj)

    obj.pub.publish(Twist())
    obj.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()