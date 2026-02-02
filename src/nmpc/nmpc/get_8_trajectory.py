import numpy as np

class Figure8Trajectory:
    def __init__(self, A=1.5, B=1.5, omega=0.8, z_ref=1.0):
        self.A = A        # X方向振幅
        self.B = B        # Y方向振幅
        self.omega = omega # 频率（决定飞行速度）
        self.z_ref = z_ref # 飞行高度

    def get_pos(self, t):
        # 经典的格罗诺双纽线方程
        x = self.A * np.sin(self.omega * t)
        y = (self.B / 2.0) * np.array(np.sin(2.0 * self.omega * t))
        z = self.z_ref
        return np.array([x, y, z])
    
class Figure8Trajectory3D:
    def __init__(self, A=1.2, B=1.2, C=0.5, omega=0.8, z_ref=1.0):
        """
        A, B: 水平面的长宽
        C: 垂直方向的高度波动幅度 (例如 0.5m)
        omega: 频率
        z_ref: 基础飞行高度 (中心点高度)
        """
        self.A = A
        self.B = B
        self.C = C
        self.omega = omega
        self.z_ref = z_ref
    def set_params(self, A, B, C, omega, z_ref):
        self.A = A
        self.B = B
        self.C = C
        self.omega = omega
        self.z_ref = z_ref
    def get_pos(self, t):
        # X-Y 依然保持 8 字形状
        x = self.A * np.sin(self.omega * t)
        y = (self.B / 2.0) * np.sin(2.0 * self.omega * t)
        
        # Z 轴引入波动：让它在过中心点时上升，在边缘处下降
        z = self.z_ref + self.C * np.cos(self.omega * t)
        
        return np.array([x, y, z])