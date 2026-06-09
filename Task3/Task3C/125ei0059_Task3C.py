#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from turtlesim.msg import Pose
from turtlesim.srv import Spawn
from geometry_msgs.msg import Twist

import math
import random


class Task3C(Node):

    def __init__(self):

        super().__init__("task3c")

        self.thief_pose = None
        self.police_pose = None

        # Random target for thief
        self.goal_x = random.uniform(1.0, 8.0)
        self.goal_y = random.uniform(1.0, 8.0)

        self.goal_timer = 0.0

        # ============================
        # Spawn Police Turtle
        # ============================

        self.spawn_client = self.create_client(
            Spawn,
            "/spawn"
        )

        while not self.spawn_client.wait_for_service(
            timeout_sec=1.0
        ):
            self.get_logger().info(
                "Waiting for spawn service..."
            )

        req = Spawn.Request()

        req.x = random.uniform(1.0, 5.0)
        req.y = random.uniform(5.0, 10.0)
        req.theta = 0.0
        req.name = "police"

        future = self.spawn_client.call_async(req)

        rclpy.spin_until_future_complete(
            self,
            future
        )

        self.get_logger().info(
            "Police spawned"
        )

        # ============================
        # Subscribers
        # ============================

        self.create_subscription(
            Pose,
            "/turtle1/pose",
            self.thief_callback,
            10
        )

        self.create_subscription(
            Pose,
            "/police/pose",
            self.police_callback,
            10
        )

        # ============================
        # Publishers
        # ============================

        self.thief_pub = self.create_publisher(
            Twist,
            "/turtle1/cmd_vel",
            10
        )

        self.police_pub = self.create_publisher(
            Twist,
            "/police/cmd_vel",
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

    def thief_callback(self, msg):

        self.thief_pose = msg

    def police_callback(self, msg):

        self.police_pose = msg

    def control_loop(self):

        if self.thief_pose is None:
            return

        if self.police_pose is None:
            return

        # ==================================
        # PROVIDED THIEF LOGIC
        # ==================================

        self.goal_timer += 0.1

        # Change target every 2 seconds
        if self.goal_timer >= 2.0:

            self.goal_timer = 0.0

            self.goal_x = random.uniform(
                1.0,
                10.0
            )

            self.goal_y = random.uniform(
                1.0,
                10.0
            )

        dx = self.goal_x - self.thief_pose.x
        dy = self.goal_y - self.thief_pose.y

        distance = math.sqrt(
            dx * dx + dy * dy
        )

        desired_theta = math.atan2(
            dy,
            dx
        )

        angle_error = (
            desired_theta -
            self.thief_pose.theta
        )

        while angle_error > math.pi:
            angle_error -= 2 * math.pi

        while angle_error < -math.pi:
            angle_error += 2 * math.pi

        thief_cmd = Twist()

        thief_cmd.angular.z = (
            6.0 * angle_error
        )

        if abs(angle_error) < 0.4:

            thief_cmd.linear.x = 4.0

        else:

            thief_cmd.linear.x = 0.0

        self.thief_pub.publish(
            thief_cmd
        )

        # ==================================
        # STUDENT SECTION
        # ==================================

        #
        # Objective:
        # Catch turtle1
        #
        # Available:
        # self.thief_pose
        # self.police_pose
        # self.police_pub
        #
        # Publish velocity commands
        # using self.police_pub
        #
        # Do not modify thief logic.
        #
        px = self.police_pose.x
        py = self.police_pose.y
        pth = self.police_pose.theta

        tx = self.thief_pose.x
        ty = self.thief_pose.y
        tth = self.thief_pose.theta

        dx = tx - px
        dy = ty - py

        d = math.sqrt(dx * dx + dy * dy)

        police_cmd = Twist()

        if d < 0.5:
            self.police_pub.publish(police_cmd)
            self.get_logger().info("Thief caught!")
            self.destroy_timer(self.timer)
            return

        ahead = 0.0

        if d > 4.0:
            ahead = 1.8
        elif d > 2.0:
            ahead = 1.0
        else:
            ahead = 0.0

        aim_x = tx + ahead * math.cos(tth)
        aim_y = ty + ahead * math.sin(tth)

        if aim_x < 1.0:
            aim_x = 1.0
        if aim_x > 10.0:
            aim_x = 10.0

        if aim_y < 1.0:
            aim_y = 1.0
        if aim_y > 10.0:
            aim_y = 10.0

        go_x = aim_x - px
        go_y = aim_y - py

        need = math.atan2(go_y, go_x)
        turn = need - pth

        while turn > math.pi:
            turn = turn - 2.0 * math.pi

        while turn < -math.pi:
            turn = turn + 2.0 * math.pi

        if abs(turn) > 0.6:
            police_cmd.linear.x = 0.2
            police_cmd.angular.z = 5.5 * turn
        elif d > 2.0:
            police_cmd.linear.x = 3.2
            police_cmd.angular.z = 2.5 * turn
        else:
            police_cmd.linear.x = 2.0
            police_cmd.angular.z = 3.5 * turn

        self.police_pub.publish(police_cmd)

        pass


def main(args=None):

    rclpy.init(args=args)

    node = Task3C()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()