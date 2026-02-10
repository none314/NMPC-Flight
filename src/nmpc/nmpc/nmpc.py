import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from utils.msg import Traj
from utils.srv import SolveNMPC
import numpy as np
from nmpc.nmpc_controller import NMPC_Controller
from nmpc.get_8_trajectory import *
import time
from collections import deque


class Server_nmpc(Node):

    def __init__(self):
        super().__init__('nmpc_server')
        # 订阅轨迹参数
        self.subscription = self.create_subscription(Traj, 'traj_topic', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        # 创建NMPC服务
        self.srv = self.create_service(SolveNMPC, 'nmpc_service', self.handle_nmpc_service, qos_profile=QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST, reliability=QoSReliabilityPolicy.BEST_EFFORT))# 确保服务响应及时，避免积压过多请求
        self.traj_gen = Figure8Trajectory3D()
        # 创建NMPC控制器
        self.controller = NMPC_Controller()

    def listener_callback(self, msg):
        self.traj_gen.set_params(msg.length, msg.width, msg.amplitude, msg.omega, msg.height_ref)
        # print(f"Trajectory Params Updated: length={msg.length}, width={msg.width}, amplitude={msg.amplitude}, omega={msg.omega}, height_ref={msg.height_ref}")

    def handle_nmpc_service(self, request, response):
        current_state = np.array([
            request.x,
            request.y,
            request.z,
            request.qw,
            request.qx,
            request.qy,
            request.qz,
            request.vx,
            request.vy,
            request.vz,
            request.wx,
            request.wy,
            request.wz
        ])
        t = request.t
        _dt, _control = self.controller.nmpc_position_control(current_state, t, self.traj_gen)
        response.u0 = _control[0]
        response.u1 = _control[1]
        response.u2 = _control[2]
        response.u3 = _control[3]

        return response

def main(args=None):
    rclpy.init(args=args)

    nmpc_server = Server_nmpc()

    rclpy.spin(nmpc_server)

    nmpc_server.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()