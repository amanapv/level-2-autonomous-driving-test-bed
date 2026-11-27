import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class ProcessorNode(Node):

    def __init__(self):
        super().__init__('processor_node')

        self.subscription = self.create_subscription(
            Float32,
            '/obstacle_distance',
            self.distance_callback,
            10
        )

    def distance_callback(self, msg):
        distance = msg.data

        self.get_logger().info(
            f'Received obstacle distance: {distance:.2f} m'
        )


def main(args=None):
    rclpy.init(args=args)

    node = ProcessorNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
