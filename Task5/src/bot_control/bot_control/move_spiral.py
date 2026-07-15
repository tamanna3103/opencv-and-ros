#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

from bot_control.ik import inverse_kinematics


class TraceSpiral(Node):

    def __init__(self):

        super().__init__("trace_spiral")

        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/wheel_velocity_controller/commands",
            10
        )

        self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            10
        )

        self.timer = self.create_timer(
            0.02,
            self.control_loop
        )

        # Current Robot Pose
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Define your Spiral Parameters
        self.t = 0.0
        self.t_step = 0.035
        self.growth = 0.06
        self.max_t = 6.0 * math.pi
        self.kp = 1.0
        self.k_theta = 0.8
        self.max_velocity = 0.4
        self.max_wheel_velocity = 5.0
        self.odom_received = False
        self.finished = False

    def odom_callback(self, msg):

        # ==========================================
        # TODO:
        #
        # Update:
        #   self.x
        #   self.y
        #   self.theta
        #
        # from the received odometry message.
        #
        # ==========================================
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        self.theta = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.odom_received = True
        


    def control_loop(self):

        # ==========================================
        # TODO:
        #
        # Increment the trajectory parameter.
        #
        # Generate the desired point on an
        # Archimedean Spiral.
        #
        # Calculate the position error.
        #
        # Compute the required robot velocity
        # (vx, vy, omega) using the position error.
        #
        # Use inverse_kinematics() to obtain
        # wheel angular velocities.
        #
        # Publish the wheel angular velocities
        # using Float64MultiArray.
        #
        # ==========================================

        
        if not self.odom_received:
            return

        if self.finished:
            msg = Float64MultiArray()
            msg.data = [0.0, 0.0, 0.0]
            self.publisher.publish(msg)
            return

        self.t += self.t_step

        if self.t >= self.max_t:
            self.finished = True
            msg = Float64MultiArray()
            msg.data = [0.0, 0.0, 0.0]
            self.publisher.publish(msg)
            return

        radius = self.growth * self.t

        target_x = radius * math.cos(self.t)
        target_y = radius * math.sin(self.t)

        ex = target_x - self.x
        ey = target_y - self.y

        vx_world = self.kp * ex
        vy_world = self.kp * ey

        vx_world = max(-self.max_velocity, min(self.max_velocity, vx_world))
        vy_world = max(-self.max_velocity, min(self.max_velocity, vy_world))

        vx = (
            math.cos(self.theta) * vx_world
            + math.sin(self.theta) * vy_world
        )

        vy = (
            -math.sin(self.theta) * vx_world
            + math.cos(self.theta) * vy_world
        )

        omega = -self.k_theta * self.theta

        wl, wr, wb = inverse_kinematics(
            vx,
            vy,
            omega
        )

        wl = max(-self.max_wheel_velocity, min(self.max_wheel_velocity, wl))
        wr = max(-self.max_wheel_velocity, min(self.max_wheel_velocity, wr))
        wb = max(-self.max_wheel_velocity, min(self.max_wheel_velocity, wb))

        msg = Float64MultiArray()
        msg.data = [wl, wr, wb]

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = TraceSpiral()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()