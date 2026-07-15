#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose2D
from std_msgs.msg import Float64MultiArray

from bot_control.ik import inverse_kinematics


class GoToGoal(Node):

    def __init__(self):

        super().__init__("go_to_goal")

        ####################################################
        ## Subscriber
        ####################################################

        self.create_subscription(
            Pose2D,
            "/bot_pose",
            self.pose_callback,
            10
        )

        ####################################################
        ## Publisher
        ####################################################

        self.cmd_pub = self.create_publisher(
            Float64MultiArray,
            "/wheel_velocity_controller/commands",
            10
        )

        ####################################################
        ## Robot Pose
        ####################################################

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0

        ####################################################
        ## Goal Points
        ##
        ## Copy the corner marker coordinates
        ## obtained in Task 5C.
        ####################################################

        # Order: Marker 4 -> Marker 8 -> Marker 12 -> Marker 10
        # Safe inside points are used instead of exact border marker centers.

        self.goal_points = [
            (160.0, 640.0),      # Near Marker 4
            (160.0, 160.0),      # Near Marker 8
            (640.0, 640.0),      # Near Marker 12
            (640.0, 160.0)       # Near Marker 10
        ]

        self.current_goal = 0

        ####################################################
        ## Controller Parameters
        ####################################################

        self.kp = 0.45

        self.goal_threshold = 90

        self.max_velocity = 0.8

        self.max_wheel_speed = 6.0

        # Calibration variables

        self.mode = "wait"

        self.count = 0

        self.start_x = 0.0
        self.start_y = 0.0

        self.vx_dx = 0.0
        self.vx_dy = 0.0

        self.vy_dx = 0.0
        self.vy_dy = 0.0

        self.log_count = 0

        ####################################################

        self.get_logger().info(
            "Go To Goal Node Started."
        )

    ########################################################

    def pose_callback(self, msg):

        ####################################################
        ## TODO 1
        ##
        ## Update robot pose using
        ## Pose2D message.
        ##
        ####################################################

        self.robot_x = msg.x
        self.robot_y = msg.y
        self.robot_theta = msg.theta

        ####################################################
        ## Calibration Stage
        ####################################################

        if self.mode == "wait":

            cmd = Float64MultiArray()
            cmd.data = [0.0, 0.0, 0.0]
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count > 10:

                self.start_x = self.robot_x
                self.start_y = self.robot_y

                self.count = 0
                self.mode = "test_vx"

                self.get_logger().info(
                    "Calibration: testing vx"
                )

            return

        if self.mode == "test_vx":

            wl, wr, wb = inverse_kinematics(
                0.35,
                0.0,
                0.0
            )

            cmd = Float64MultiArray()
            cmd.data = [wl, wr, wb]
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count > 8:

                self.vx_dx = self.robot_x - self.start_x
                self.vx_dy = self.robot_y - self.start_y

                cmd = Float64MultiArray()
                cmd.data = [0.0, 0.0, 0.0]
                self.cmd_pub.publish(cmd)

                self.count = 0
                self.mode = "pause_1"

                self.get_logger().info(
                    f"vx test dx={self.vx_dx:.2f}, dy={self.vx_dy:.2f}"
                )

            return

        if self.mode == "pause_1":

            cmd = Float64MultiArray()
            cmd.data = [0.0, 0.0, 0.0]
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count > 8:

                self.start_x = self.robot_x
                self.start_y = self.robot_y

                self.count = 0
                self.mode = "test_vy"

                self.get_logger().info(
                    "Calibration: testing vy"
                )

            return

        if self.mode == "test_vy":

            wl, wr, wb = inverse_kinematics(
                0.0,
                0.35,
                0.0
            )

            cmd = Float64MultiArray()
            cmd.data = [wl, wr, wb]
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count > 8:

                self.vy_dx = self.robot_x - self.start_x
                self.vy_dy = self.robot_y - self.start_y

                cmd = Float64MultiArray()
                cmd.data = [0.0, 0.0, 0.0]
                self.cmd_pub.publish(cmd)

                self.count = 0
                self.mode = "run"

                self.get_logger().info(
                    f"vy test dx={self.vy_dx:.2f}, dy={self.vy_dy:.2f}"
                )

                self.get_logger().info(
                    "Calibration complete. Starting path."
                )

            return

        ####################################################
        ## TODO 2
        ##
        ## Check whether all goals
        ## have been reached.
        ##
        ####################################################

        if self.current_goal >= len(self.goal_points):

            cmd = Float64MultiArray()
            cmd.data = [
                0.0,
                0.0,
                0.0
            ]

            self.cmd_pub.publish(cmd)

            return

        ####################################################
        ## TODO 3
        ##
        ## Obtain the current goal
        ## coordinates.
        ##
        ####################################################

        goal_x, goal_y = self.goal_points[self.current_goal]

        ####################################################
        ## TODO 4
        ##
        ## Compute position error
        ##
        ## ex
        ## ey
        ##
        ####################################################

        ex = goal_x - self.robot_x
        ey = goal_y - self.robot_y

        ####################################################
        ## TODO 5
        ##
        ## Compute Euclidean distance
        ## from the current goal.
        ####################################################

        distance = math.sqrt(
            ex * ex
            + ey * ey
        )

        ####################################################
        ## TODO 6
        ##
        ## If distance is less than
        ## goal_threshold,
        ##
        ## move to next goal.
        ####################################################

        if distance < self.goal_threshold:

            self.get_logger().info(
                f"Reached goal {self.current_goal + 1}"
            )

            self.current_goal += 1

            cmd = Float64MultiArray()
            cmd.data = [
                0.0,
                0.0,
                0.0
            ]

            self.cmd_pub.publish(cmd)

            return

        ####################################################
        ## TODO 7
        ##
        ## Compute desired robot
        ## velocity using a
        ## proportional controller.
        ####################################################

        a = self.vx_dx
        b = self.vy_dx
        c = self.vx_dy
        d = self.vy_dy

        determinant = (
            a * d
            - b * c
        )

        if abs(determinant) < 2.0:

            self.get_logger().warn(
                "Calibration failed. Robot movement too small."
            )

            cmd = Float64MultiArray()
            cmd.data = [0.0, 0.0, 0.0]
            self.cmd_pub.publish(cmd)

            return

        vx_robot = self.kp * (
            d * ex
            - b * ey
        ) / determinant

        vy_robot = self.kp * (
            -c * ex
            + a * ey
        ) / determinant

        omega = 0.0

        ####################################################
        ## TODO 8
        ##
        ## Convert world frame velocity
        ## into robot frame velocity.
        ####################################################

        # Calibration already converts image-frame error
        # into robot-frame velocity.

        ####################################################
        ## TODO 9
        ##
        ## Limit the robot velocity.
        ####################################################

        if vx_robot > self.max_velocity:
            vx_robot = self.max_velocity

        if vx_robot < -self.max_velocity:
            vx_robot = -self.max_velocity

        if vy_robot > self.max_velocity:
            vy_robot = self.max_velocity

        if vy_robot < -self.max_velocity:
            vy_robot = -self.max_velocity

        ####################################################
        ## TODO 10
        ##
        ## Use inverse_kinematics()
        ## to compute wheel velocities.
        ####################################################

        wl, wr, wb = inverse_kinematics(
            vx_robot,
            vy_robot,
            omega
        )

        if wl > self.max_wheel_speed:
            wl = self.max_wheel_speed

        if wl < -self.max_wheel_speed:
            wl = -self.max_wheel_speed

        if wr > self.max_wheel_speed:
            wr = self.max_wheel_speed

        if wr < -self.max_wheel_speed:
            wr = -self.max_wheel_speed

        if wb > self.max_wheel_speed:
            wb = self.max_wheel_speed

        if wb < -self.max_wheel_speed:
            wb = -self.max_wheel_speed

        ####################################################
        ## TODO 11
        ##
        ## Publish wheel velocities
        ## to
        ##
        ## /wheel_velocity_controller/commands
        ####################################################

        cmd = Float64MultiArray()

        cmd.data = [
            wl,
            wr,
            wb
        ]

        self.cmd_pub.publish(cmd)

        self.log_count += 1

        if self.log_count % 20 == 0:

            self.get_logger().info(
                f"Goal {self.current_goal + 1}, distance = {distance:.2f}"
            )


############################################################


def main(args=None):

    rclpy.init(args=args)

    node = GoToGoal()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    stop_cmd = Float64MultiArray()
    stop_cmd.data = [
        0.0,
        0.0,
        0.0
    ]

    node.cmd_pub.publish(stop_cmd)

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()