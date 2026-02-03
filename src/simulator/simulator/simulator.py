import mujoco 
import mujoco.viewer as viewer
import os
import numpy as np
import rclpy
from rclpy.node import Node
from utils.msg import Traj
from utils.srv import SolveNMPC
from simulator.get_8_trajectory import *

import time
import matplotlib.pyplot as plt
from collections import deque


class Simulator(Node):

    def __init__(self):
        super().__init__('Sim')
        self.traj_gen = Figure8Trajectory3D()
        self.Sub_traj = self.create_subscription(Traj, 'traj_topic', self.listen_traj_cb, 10)
        self.Sub_traj  # prevent unused variable warning
        self.Cli_NMPC = self.create_client(SolveNMPC, 'nmpc_service')
        while not self.Cli_NMPC.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

    def listen_traj_cb(self, msg):
        # 获取轨迹消息
        # float64 length width amplitude omega height_ref
        self.traj_gen.set_params(msg.length, msg.width, msg.amplitude, msg.omega, msg.height_ref)
        # print(f"Updated Trajectory Params: length={msg.length}, width={msg.width}, amplitude={msg.amplitude}, omega={msg.omega}, height_ref={msg.height_ref}")

 
def main(args=None):
    rclpy.init(args=args)

    Sim = Simulator()

    # current_script_path = os.path.abspath(__file__)
    # current_script_dir = os.path.dirname(current_script_path)
    # xml_path = os.path.join(current_script_dir, 'crazyfile', 'scene.xml')

    m = mujoco.MjModel.from_xml_path('/home/leon/NMPC-Flight/src/simulator/simulator/crazyfile/scene.xml')
    d = mujoco.MjData(m)

    # 模拟器中生成可视化轨迹
    period = 2 * np.pi / Sim.traj_gen.omega
    viz_times = np.linspace(0, period, 120)
    static_path = [Sim.traj_gen.get_pos(t) for t in viz_times]

    # 记录无人机实时速度
    plt.ion()
    fig, ax = plt.subplots(figsize=(6, 4))
    window_size = 50
    time_history = deque([0]*window_size, maxlen=window_size)
    speed_history = deque([0]*window_size, maxlen=window_size)
    
    line, = ax.plot(list(time_history), list(speed_history), 'b-')
    ax.set_ylim(0, 5)
    ax.set_title("Real-time Velocity (m/s)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed")
    ax.grid(True)
    with viewer.launch_passive(m, d) as v:
        v.cam.distance = 3.5
        v.cam.lookat = [0, 0, 1.0]
        while v.is_running():
            step_start = time.perf_counter()

            # 绘制无人机巡线轨迹
            v.user_scn.ngeom = 0 # 重置几何体计数器
            for pos in static_path:
                mujoco.mjv_initGeom(
                    v.user_scn.geoms[v.user_scn.ngeom],
                    type=mujoco.mjtGeom.mjGEOM_SPHERE,
                    size=[0.012, 0, 0],
                    pos=pos,
                    mat=np.eye(3).flatten(),
                    rgba=[1, 1, 0, 0.1] # 10% 透明度黄色
                )
                v.user_scn.ngeom += 1

            # 获取无人机当前状态
            _pos = d.qpos[0:3]
            _vel = d.qvel[0:3]
            _sensor_data = d.sensordata
            quat = _sensor_data[6:10]  
            omega = _sensor_data[0:3]
            
            # current_state = np.array([
            #     _pos[0], _pos[1], _pos[2], 
            #     quat[0], quat[1], quat[2], quat[3], 
            #     _vel[0], _vel[1], _vel[2], 
            #     omega[0], omega[1], omega[2]
            # ])
            # 构造 NMPC 服务请求
            req = SolveNMPC.Request()
            req.x = _pos[0]
            req.y = _pos[1]
            req.z = _pos[2]
            req.qw = quat[0]
            req.qx = quat[1]
            req.qy = quat[2]
            req.qz = quat[3]
            req.vx = _vel[0]
            req.vy = _vel[1]
            req.vz = _vel[2]
            req.wx = omega[0]
            req.wy = omega[1]
            req.wz = omega[2]
            req.t = d.time
            # 调用 NMPC 服务
            future = Sim.Cli_NMPC.call_async(req)
            # 打印当前状态#
            # print(f"current state: {req.x:.2f}, {req.y:.2f}, {req.z:.2f}, {req.vx:.2f}, {req.vy:.2f}, {req.vz:.2f} at time {req.t:.2f}s")
            rclpy.spin_until_future_complete(Sim, future)
            if future.result() is not None:
                _control = np.array([
                    future.result().u0,
                    future.result().u1,
                    future.result().u2,
                    future.result().u3
                ])
            else:
                Sim.get_logger().error('Exception while calling service: %r' % future.exception())
                continue
            # 打印控制输入#
            # print(f"control input: {_control}")
            # 执行控制
            d.actuator('motor1').ctrl[0] = _control[0]
            d.actuator('motor2').ctrl[0] = _control[1]
            d.actuator('motor3').ctrl[0] = _control[2]
            d.actuator('motor4').ctrl[0] = _control[3]

            mujoco.mj_step(m, d)

            speed = np.linalg.norm(d.qvel[0:3])

            # 更新统计图表数据
            if d.time % (m.opt.timestep * 5) < m.opt.timestep:  # 每 5 步更新一次图表
                time_history.append(d.time)
                speed_history.append(speed)
                
                line.set_xdata(list(time_history))
                line.set_ydata(list(speed_history))
                ax.set_xlim(time_history[0], time_history[-1])  # 时间轴随动

                fig.canvas.draw()
                fig.canvas.flush_events()

            v.sync()
            # 时间同步
            elapsed = time.perf_counter() - step_start
            if elapsed < m.opt.timestep:
                time.sleep(m.opt.timestep - elapsed)
    rclpy.spin(Sim)
    Sim.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()