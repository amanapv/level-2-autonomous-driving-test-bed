import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class SensorNode(Node):

    def __init__(self):
        super().__init__('sensor_node')

        self.publisher = self.create_publisher(
            Float32,
            '/obstacle_distance',
            10
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_sensor_data
        )

        self.distance = 2.0

    def publish_sensor_data(self):
        msg = Float32()
        msg.data = self.distance

        self.publisher.publish(msg)

        self.get_logger().info(
            f'Obstacle distance: {msg.data:.2f} m'
        )


def main(args=None):
    rclpy.init(args=args)

    node = SensorNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
