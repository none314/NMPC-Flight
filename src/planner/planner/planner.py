import rclpy
from rclpy.node import Node

from utils.msg import Traj


class PlannerPublisher(Node):

    def __init__(self):
        super().__init__('planner_publisher')
        self.publisher_ = self.create_publisher(Traj, 'traj_topic', 10)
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

def main(args=None):
    rclpy.init(args=args)

    planner_publisher = PlannerPublisher()

    rclpy.spin(planner_publisher)

    planner_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()