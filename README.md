# NMPC-Flight

本项目基于 ROS2，采用 NMPC实现无人机飞行控制。项目拆分为三个 ROS 节点：路径规划节点（planner）、NMPC 控制节点（nmpc）、模拟器节点（simulator）。路径规划节点输出固定路径，仅用于验证项目可行性。

## Requirements

- Ubuntu 20.04
- ROS2 Foxy
- Python >=3.8
- acados（用于 NMPC 求解器）
- mujoco ==3.2.3


## Quick Start

1. 安装 ROS2。
2. 安装 acados（参考 [docs.acados.org/installation](https://docs.acados.org/installation)）。
3. 克隆本项目：
   ```zsh
   git clone <本项目地址>
   cd NMPC-Flight
   ```
4. 编译项目：
   ```zsh
   colcon build
   ```
5. 启动全部节点：
   ```zsh
   source install/setup.zsh
   ros2 launch ./src/launch/uavNmpc_launch.py 
   ```

---

