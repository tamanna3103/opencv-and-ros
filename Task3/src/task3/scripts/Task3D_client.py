#!/usr/bin/env python3

# Write your client implementation here.

import rclpy
from rclpy.node import Node

from task3.srv import PrimeFactors


class FactorClient(Node):
    def __init__(self):
        super().__init__("task3d_client")

        self.cli = self.create_client(PrimeFactors, "prime_factors")

        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting...")

    def ask(self, n):
        req = PrimeFactors.Request()
        req.number = n

        call = self.cli.call_async(req)

        rclpy.spin_until_future_complete(self, call)

        return call.result()


def main(args=None):
    rclpy.init(args=args)

    obj = FactorClient()

    n = int(input("Enter number: "))

    res = obj.ask(n)

    print("Prime factors are:", list(res.factors))

    obj.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()