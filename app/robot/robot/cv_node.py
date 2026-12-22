"""Заглушка CV-ноды (компьютерное зрение) — будет реализована позже."""

import rclpy
from rclpy.node import Node


class CvNode(Node):
    """Нода компьютерного зрения (пока не реализована)."""

    def __init__(self):
        super().__init__("barista_cv")
        self.get_logger().info("CV node: пока не реализована")


def main(args=None):
    rclpy.init(args=args)
    node = CvNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
