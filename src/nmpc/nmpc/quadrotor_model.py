from acados_template import AcadosModel
from casadi import SX, vertcat

# 常量
g0  = 9.8066     # [m.s^2] 重力加速度
mass  = 33e-3    # [kg] 总质量
Ixx = 1.395e-5   # [kg.m^2] 绕x轴转动惯量
Iyy = 1.395e-5   # [kg.m^2] 绕y轴转动惯量
Izz = 2.173e-5   # [kg.m^2] 绕z轴转动惯量
Cd  = 7.9379e-06 # [Nm/krpm^2] 电机反扭系数
Ct  = 3.25e-4    # [N/krpm^2] 电机推力系数
dq  = 65e-3      # [m] 对角线电机中心之间的距离
len   = dq/2     # [m] 电机中心与旋转轴之间的距离

def export_model()-> AcadosModel:

    model_name = 'crazyflie'

    # 世界坐标系下位置
    px = SX.sym('px')
    py = SX.sym('py')
    pz = SX.sym('pz')
    # 四元数
    q0 = SX.sym('q0')
    q1 = SX.sym('q1')
    q2 = SX.sym('q2')
    q3 = SX.sym('q3')
    # 世界坐标系下速度
    vx = SX.sym('vx')
    vy = SX.sym('vy')
    vz = SX.sym('vz')
    # 机体坐标系下角速度
    wx = SX.sym('wx')
    wy = SX.sym('wy')
    wz = SX.sym('wz')
    # 构建状态向量
    x = vertcat(px, py, pz, q0, q1, q2, q3, vx, vy, vz, wx, wy, wz)

    # 系统控制输入: 四个电机的转速
    w1 = SX.sym('w1')
    w2 = SX.sym('w2')
    w3 = SX.sym('w3')
    w4 = SX.sym('w4')
    u = vertcat(w1, w2, w3, w4)

    # 状态向量导数
    px_dot = SX.sym('px_dot')
    py_dot = SX.sym('py_dot')
    pz_dot = SX.sym('pz_dot')
    q0_dot = SX.sym('q0_dot')
    q1_dot = SX.sym('q1_dot')
    q2_dot = SX.sym('q2_dot')
    q3_dot = SX.sym('q3_dot')
    vx_dot = SX.sym('vx_dot')
    vy_dot = SX.sym('vy_dot')
    vz_dot = SX.sym('vz_dot')
    wx_dot = SX.sym('wx_dot')
    wy_dot = SX.sym('wy_dot')
    wz_dot = SX.sym('wz_dot')

    xdot = vertcat(px_dot, py_dot, pz_dot, q0_dot, q1_dot, q2_dot, q3_dot, vx_dot, vy_dot, vz_dot, wx_dot, wy_dot, wz_dot)

    # 位置求导
    px_d = vx
    py_d = vy
    pz_d = vz

    # 速度求导
    _thrust_acc_b = Ct*(w1**2 + w2**2 + w3**2 + w4**2) / mass  # 机体坐标系中推力引起的加速度
    # 将机体坐标系推力加速度转换为世界坐标系推力加速度
    _thrust_accx_w = 2*(q1*q3+q0*q2)*_thrust_acc_b
    _thrust_accy_w = 2*(-q0*q1+q2*q3)*_thrust_acc_b
    _thrust_accz_w = 2*(0.5-q1**2-q2**2)*_thrust_acc_b
    vx_d = _thrust_accx_w
    vy_d = _thrust_accy_w
    vz_d = _thrust_accz_w - g0  # 重力加速度

    # 四元数求导
    q0_d = -(q1*wx)/2 - (q2*wy)/2 - (q3*wz)/2
    q1_d =  (q0*wx)/2 - (q3*wy)/2 + (q2*wz)/2
    q2_d =  (q3*wx)/2 + (q0*wy)/2 - (q1*wz)/2
    q3_d =  (q1*wy)/2 - (q2*wx)/2 + (q0*wz)/2
    
    # 角速度导数
    # 计算三轴扭矩输入
    mx = Ct*len*(  w1**2 - w2**2 - w3**2 + w4**2)
    my = Ct*len*( -w1**2 - w2**2 + w3**2 + w4**2)
    mz = Cd*  ( -w1**2 + w2**2 - w3**2 + w4**2)

    wx_d = (mx + Iyy*wy*wz - Izz*wy*wz)/Ixx
    wy_d = (my - Ixx*wx*wz + Izz*wx*wz)/Iyy
    wz_d = (mz + Ixx*wx*wy - Iyy*wx*wy)/Izz

    # 构建显式表达式和隐式表达式
    f_expl = vertcat(px_d, py_d, pz_d, q0_d, q1_d, q2_d, q3_d, vx_d, vy_d, vz_d, wx_d, wy_d, wz_d)
    f_impl = xdot - f_expl

    # algebraic variables
    z = []
    # parameters
    p = []
    # dynamics
    model = AcadosModel()

    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl
    model.x = x
    model.xdot = xdot
    model.u = u
    model.z = z
    model.p = p
    model.name = model_name

    return model
