#!/usr/bin/env python3

#Write your implementation

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Spiral(Node):
    def __init__(self):
        super().__init__("bonus_task3a")

        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)

        self.t = 0.0
        self.dt = 0.05
        self.end_time = 35.0

        self.speed = 1.0
        self.turn = 2.5

        self.timer = self.create_timer(self.dt, self.run)

    def run(self):
        vel = Twist()

        if self.t < self.end_time:
            vel.linear.x = self.speed

            now_turn = self.turn - 0.045 * self.t

            if now_turn < 0.45:
                now_turn = 0.45

            vel.angular.z = now_turn

            self.pub.publish(vel)
            self.t = self.t + self.dt
        else:
            self.pub.publish(vel)
            self.get_logger().info("Spiral path completed")
            self.destroy_timer(self.timer)


def main(args=None):
    rclpy.init(args=args)

    obj = Spiral()
    rclpy.spin(obj)

    obj.pub.publish(Twist())
    obj.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()