from acados_template import AcadosOcp, AcadosOcpSolver
from nmpc.quadrotor_model import export_model, g0, mass, Ct
import numpy as np
import casadi as ca
from os.path import dirname, join, abspath
import time

np.set_printoptions(suppress=True)  # 禁用科学计数法输出


class NMPC_Controller:
    def __init__(self):
        self.ocp = AcadosOcp()
        self.model = export_model()

        self.Tf = 0.75                      # 预测时间长度(s)
        self.N = 50                         # 预测步数(节点数量)
        self.nx = self.model.x.rows()       # 状态维度 13维度
        self.nu = self.model.u.rows()       # 控制输入维度 4维度
        self.ny = self.nx + self.nu         # 评估维度
        self.ny_e = self.nx                 # 终端评估维度

        # set prediction horizon
        self.ocp.solver_options.N_horizon = self.N
        self.ocp.solver_options.tf = self.Tf

        # parameters
        self.g0  = g0
        self.mass  = mass
        self.Ct  = Ct

        # bounds
        self.hov_w = np.sqrt((self.mass*self.g0)/(4*self.Ct))  # 悬停时单个电机推力
        # print(f"hovor speed: {self.hov_w} krpm")

        # cost matrices
        Q = np.eye(self.nx)
        Q[0,0] = 300.0      # x
        Q[1,1] = 300.0      # y
        Q[2,2] = 500.0      # z
        Q[3,3] = 0.0        # qw
        Q[4,4] = 0.0        # qx
        Q[5,5] = 0.0        # qy
        Q[6,6] = 0.0        # qz
        Q[7,7] = 1.0        # vbx
        Q[8,8] = 1.0        # vby
        Q[9,9] = 4.0        # vbz
        Q[10,10] = 0.05     # wx
        Q[11,11] = 0.05     # wy
        Q[12,12] = 10.0     # wz

        R = np.eye(self.nu) * 0.01 # w1 w2 w3 w4

        # path cost
        self.ocp.cost.cost_type = 'NONLINEAR_LS'
        self.model.cost_y_expr = ca.vertcat(self.model.x, self.model.u)
        self.ocp.cost.yref = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, self.hov_w, self.hov_w, self.hov_w, self.hov_w])
        self.ocp.cost.W = ca.diagcat(Q, R).full()

        # terminal cost
        self.ocp.cost.cost_type_e = 'NONLINEAR_LS'
        self.model.cost_y_expr_e = self.model.x
        self.ocp.cost.yref_e = np.array([0.0, 0.0, 0.0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
        self.ocp.cost.W_e = 50.0 * Q

        # set constraints
        self.max_speed = 22.0  # 电机最高转速(krpm)
        self.ocp.constraints.lbu = np.array([0.0, 0.0, 0.0, 0.0])
        self.ocp.constraints.ubu = np.array([+self.max_speed,+self.max_speed,+self.max_speed,+self.max_speed])  # 电机最高转速输入
        self.ocp.constraints.idxbu = np.array([0, 1, 2, 3])  # 所有电机转速参与评估
        
        self.ocp.constraints.x0  = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])  # 初始状态

        # ocp.solver_options.qp_solver = 'FULL_CONDENSING_QPOASES'
        # self.ocp.solver_options.qp_solver = 'FULL_CONDENSING_HPIPM'  
        self.ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'  
        self.ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
        self.ocp.solver_options.integrator_type = 'ERK'
        self.ocp.solver_options.print_level = 0

        self.ocp.solver_options.nlp_solver_type = 'SQP_RTI'  # 更快 ~100Hz
        # self.ocp.solver_options.nlp_solver_type = 'SQP'  # ~10Hz

        self.ocp.model = self.model
        
        self.acados_solver = AcadosOcpSolver(self.ocp, json_file = 'acados_ocp.json')
        print("NMPC Controller Init Done")
    
    def calc_motor_input(self, krpm):
        """归一化电机输入 0~1"""
        _input = (krpm**2) / (self.max_speed**2)
        return np.clip(_input, 0, 1)

    def nmpc_position_control(self, current_state, current_time, traj_gen):
        # current_state当前状态: [x, y, z, qw, qx, qy, qz, vbx, vby, vbz, wx, wy, wz] 
        # goal_state目标状态:    [x, y, z, qw, qx, qy, qz, vbx, vby, vbz, wx, wy, wz]     

        # Set initial condition
        self.acados_solver.set(0, 'lbx', current_state)
        self.acados_solver.set(0, 'ubx', current_state)

        # Set Goal State
        for i in range(self.N):
            t_predict = current_time + i * self.Tf / self.N
            ref_pos = traj_gen.get_pos(t_predict)
            yref_i = np.zeros(self.ny)
            yref_i[0:3] = ref_pos              # 设置位置参考
            yref_i[3:7] = np.array([1, 0, 0, 0]) # 期望姿态：水平
            yref_i[13:17] = self.hov_w          # 期望控制：悬停转速
            
            # 将第 i 步的参考点喂给求解器
            self.acados_solver.set(i, "yref", yref_i)

        # 设置终端参考 (Terminal cost reference, 第 N 步)
        t_terminal = current_time + self.Tf
        ref_pos_N = traj_gen.get_pos(t_terminal)
        yref_N = np.zeros(self.ny_e)
        yref_N[0:3] = ref_pos_N
        yref_N[3:7] = np.array([1, 0, 0, 0])
        self.acados_solver.set(self.N, "yref", yref_N)

        # Solve NMPC
        _start = time.perf_counter()
        status = self.acados_solver.solve()
        _end = time.perf_counter()
        if status != 0:
            raise Exception(f'acados returned status {status}.')
        
        # Get Solution
        simX = np.ndarray((self.N + 1, self.nx))        
        simU = np.ndarray((self.N, self.nu))
        for i in range(self.N):
            simU[i, :] = self.acados_solver.get(i, "u")
            simX[i, :] = self.acados_solver.get(i, "x")
        simX[self.N, :] = self.acados_solver.get(self.N, "x")

        simU[0][0] = self.calc_motor_input(simU[0][0])
        simU[0][1] = self.calc_motor_input(simU[0][1])
        simU[0][2] = self.calc_motor_input(simU[0][2])
        simU[0][3] = self.calc_motor_input(simU[0][3])
        _dt = _end - _start
        return _dt, simU[0]  # 返回最近控制输入 4 Vector,已归一化处理

    # def nmpc_position_control(self, current_state, current_time, traj_gen):
    #     # goal_pos: 目标三维位置[x y z]
    #     goal_state = np.array([goal_pos[0], goal_pos[1], goal_pos[2], 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    #     _dt, control = self.nmpc_state_control(current_state, goal_state)
    #     return _dt, control
