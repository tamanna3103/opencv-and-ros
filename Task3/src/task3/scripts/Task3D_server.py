#!/usr/bin/env python3

# Write your server implementation here.

import rclpy
from rclpy.node import Node

from task3.srv import PrimeFactors


class FactorServer(Node):
    def __init__(self):
        super().__init__("task3d_server")

        self.srv = self.create_service(
            PrimeFactors,
            "prime_factors",
            self.send_answer
        )

        self.get_logger().info("Server started")

    def send_answer(self, req, res):
        n = req.number
        div = 2
        ans = []

        if n <= 1:
            res.factors = ans
            return res

        while n > 1:
            if n % div == 0:
                ans.append(div)
                n = n // div
            else:
                div = div + 1

        res.factors = ans
        self.get_logger().info("Answer sent")

        return res


def main(args=None):
    rclpy.init(args=args)

    obj = FactorServer()
    rclpy.spin(obj)

    obj.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()