import rclpy
from rclpy.node import Node

from path_utils.msg import Traj


class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        self.publisher_ = self.create_publisher(Traj, 'topic', 10)
        timer_period = 0.5  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        msg = Traj()
        msg.length = 1.5
        msg.width = 1.5
        msg.amplitude = 0.5
        msg.omega = 2.0
        msg.height_ref = 1.0
        self.publisher_.publish(msg)
        # self.get_logger().info(f'Publishing: "{msg.length}, {msg.width}, {msg.amplitude}, {msg.omega}, {msg.height_ref}"')
        self.i += 1


def main(args=None):
    rclpy.init(args=args)

    planner_publisher = MinimalPublisher()

    rclpy.spin(planner_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    planner_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()