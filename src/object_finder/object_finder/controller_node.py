import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

class ExploreController(Node):
    def __init__(self):
        super().__init__('explore_controller')
        self.sub = self.create_subscription(Bool, '/object_detected', self.detected_callback, 10)
        self.pub = self.create_publisher(Bool, '/explore/resume', 10)
        self.stopped = False

    def detected_callback(self, msg):

        if msg.data and not self.stopped:
            # Object detected — pause exploration so the robot can approach it
            self.get_logger().info('Object detected — pausing exploration')
            self.pub.publish(Bool(data=False))
            self.stopped = True

        elif not msg.data and self.stopped:
            # Object lost — resume exploration to keep searching
            self.get_logger().info('Object lost — resuming exploration')
            self.pub.publish(Bool(data=True))
            self.stopped = False


def main(args=None):
    rclpy.init(args=args)
    node = ExploreController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()