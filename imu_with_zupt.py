#!/usr/bin/env python
"""
基于 HEBI mobileIO 的 IMU 数据进行位置计算
添加零速度更新(ZUPT)和漂移抑制
"""
import time
import hebi
import numpy as np
from scipy.spatial.transform import Rotation
from collections import deque
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from imu_filters import KalmanFilter1D, LowPassFilter, MedianFilter

# === Initialize Filters ===
print("Initializing filters...")
# Kalman filter for acceleration (X, Y, Z)
kalman_accel_x = KalmanFilter1D(process_variance=8e-3, measurement_variance=4e-2)
kalman_accel_y = KalmanFilter1D(process_variance=8e-3, measurement_variance=4e-2)
kalman_accel_z = KalmanFilter1D(process_variance=8e-3, measurement_variance=4e-2)

# Low-pass filter for velocity (X, Y, Z)
lpf_vel_x = LowPassFilter(alpha=0.3)
lpf_vel_y = LowPassFilter(alpha=0.3)
lpf_vel_z = LowPassFilter(alpha=0.3)

# Median filter for position (X, Y, Z)
median_pos_x = MedianFilter(window_size=5)
median_pos_y = MedianFilter(window_size=5)
median_pos_z = MedianFilter(window_size=5)

print("✓ Filters initialized\n")












# === 参数配置 ===
IMU_FREQUENCY = 200  # Hz
CALCULE_FREQUENCY = 16 # Hz
DELTA_TIME = 1.0 / CALCULE_FREQUENCY
GRAVITY = 0  # m/s^2
COUNT_NO_MOTION = 100  # 初始静止采样数

# 漂移抑制参数
ACCEL_THRESHOLD = 0.15  # m/s² - 加速度阈值，低于此值认为静止
GYRO_THRESHOLD = 0.1  # rad/s - 角速度阈值
ZUPT_WINDOW = 10        # 连续多少帧低于阈值才认为静止
VELOCITY_DECAY = 0.98   # 速度衰减系数（防止缓慢漂移）

# 矫正参数
K_ACCEL = np.array([1.0, 1.0, 1.0])
K_GYRO = np.array([1.0, 1.0, 1.0])
BIAS_ACCEL = np.array([-0.02, -0.05, -0.15])  # 需要根据实际传感器标定调整

# === HEBI 连接 ===
lookup = hebi.Lookup()
time.sleep(2)
mobile = lookup.get_group_from_names(['HEBI'], ['mobileIO'])

if mobile is None:
    raise RuntimeError("未找到 mobileIO 模块")

mobile.feedback_frequency = IMU_FREQUENCY
print("已连接到 mobileIO")
print(f"反馈频率已设置为: {mobile.feedback_frequency} Hz\n")

# === 初始化变量 ===
bias_gyro = np.array([0.0, 0.0, 0.0])
bias_accel_measured = np.array([0.0, 0.0, 0.0])  # 测量的加速度零偏
gyro_samples = []
accel_samples = []  # 用于标定加速度零偏

position = np.array([0.0, 0.0, 0.0])
velocity = np.array([0.0, 0.0, 0.0])
a_line_last = np.array([0.0, 0.0, 0.0])
velocity_last = np.array([0.0, 0.0, 0.0])
quaternion = None

# ZUPT 相关变量
accel_magnitude_buffer = deque(maxlen=ZUPT_WINDOW)
gyro_magnitude_buffer = deque(maxlen=ZUPT_WINDOW)
is_stationary = False
stationary_count = 0

count = 0
is_calibrated = False

# === 绘图相关变量 ===
PLOT_BUFFER_SIZE = 500  # 显示最近500个数据点
velocity_x_history = deque(maxlen=PLOT_BUFFER_SIZE)
time_history = deque(maxlen=PLOT_BUFFER_SIZE)
plot_enabled = True  # 是否启用绘图
UPDATE_INTERVAL = 50  # 动画更新间隔（毫秒）

# 创建图形
if plot_enabled:
    print("设置实时图形界面...")
    plt.style.use('seaborn-v0_8-darkgrid')
    fig, ax = plt.subplots(figsize=(10, 6))
    line, = ax.plot([], [], 'b-', linewidth=2, label='Velocity X')
    ax.axhline(y=0, color='r', linestyle='--', alpha=0.3, label='Zero')
    ax.set_xlabel('Time (s)', fontsize=12)
    ax.set_ylabel('Velocity X (m/s)', fontsize=12)
    ax.set_title('Real-time X-axis Velocity', fontsize=14, fontweight='bold')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    ax.set_ylim(-1, 1)  # 初始Y轴范围
    plt.tight_layout()

time.sleep(2)

# 用于测量实际采样频率
last_time = None
dt_samples = []
measured_frequency = 0.0

print("正在测量采样频率和陀螺仪零偏标定，请保持设备静止...")

# 测试连接
print("正在测试反馈连接...")
test_count = 0
while test_count < 5:
    fbk_test = mobile.get_next_feedback(timeout_ms=1000)
    if fbk_test is not None:
        print(f"✓ 成功接收反馈 #{test_count + 1}")
        test_count += 1
    else:
        print("✗ 未收到反馈")
        time.sleep(0.5)

print("\n开始正式采集数据...\n")

# === 用于存储全局状态的变量 ===
start_time = time.time()

# === 数据采集和绘图更新函数 ===
def update_plot(frame):
    """采集数据并更新图表 - 由 FuncAnimation 调用"""
    global count, is_calibrated, position, velocity, a_line_last, velocity_last
    global quaternion, is_stationary, stationary_count, last_time, measured_frequency
    global ax, line  # matplotlib 绘图对象
    
    # 获取反馈数据
    fbk = mobile.get_next_feedback(timeout_ms=100)
    
    if fbk is None:
        return line,
    
    # 获取 IMU 数据
    accel = fbk.accelerometer.flatten() if fbk.accelerometer is not None else None
    gyro = fbk.gyro.flatten() if fbk.gyro is not None else None
    orientation = fbk.orientation.flatten() if fbk.orientation is not None else None
    
    if accel is None or gyro is None or orientation is None:
        return line,
    if len(accel) < 3 or len(gyro) < 3 or len(orientation) < 4:
        return line,
    
    accel_x, accel_y, accel_z = accel[0], accel[1], accel[2]
    gx, gy, gz = gyro[0], gyro[1], gyro[2]
    
    # 四元数转换 [w,x,y,z] -> [x,y,z,w]
    qw, qx, qy, qz = orientation[0], orientation[1], orientation[2], orientation[3]
    quaternion = np.array([qx, qy, qz, qw])
    
    # === 测量实际采样频率 ===
    global last_time
    current_time = time.perf_counter()
    if last_time is not None:
        dt_actual = current_time - last_time
        dt_samples.append(dt_actual)
        if len(dt_samples) > 100:
            dt_samples.pop(0)
    last_time = current_time
    
    # === 数据矫正 ===
    a = np.array([accel_x, accel_y, accel_z]) * K_ACCEL - BIAS_ACCEL
    w = np.array([gx, gy, gz]) * K_GYRO - bias_gyro
    
    # === 计算线加速度（去除重力） ===
    rot = Rotation.from_quat(quaternion)
    R = rot.as_matrix()
    
    # 转换到世界坐标系
    a_line = R @ a
    
    # 减去标定时测得的加速度零偏
    a_line = a_line - bias_accel_measured
    
    # 滤波
    a_line[0] = kalman_accel_x.update(a_line[0])
    a_line[1] = kalman_accel_y.update(a_line[1])
    a_line[2] = kalman_accel_z.update(a_line[2])
    
    # === 零速度检测(ZUPT) ===
    accel_mag = np.linalg.norm(a_line)
    gyro_mag = np.linalg.norm(w)
    
    accel_magnitude_buffer.append(accel_mag)
    gyro_magnitude_buffer.append(gyro_mag)
    
    # 判断是否静止
    if len(accel_magnitude_buffer) >= ZUPT_WINDOW:
        avg_accel = np.mean(accel_magnitude_buffer)
        avg_gyro = np.mean(gyro_magnitude_buffer)
        
        if avg_accel < ACCEL_THRESHOLD and avg_gyro < GYRO_THRESHOLD:
            is_stationary = True
            stationary_count += 1
        else:
            is_stationary = False
            stationary_count = 0
    
    # === 速度和位置积分 ===
    if is_stationary:
        velocity = velocity * 0.8
        if stationary_count > 20:
            velocity = np.array([0.0, 0.0, 0.0])
    else:
        velocity = velocity + 0.5 * (a_line + a_line_last) * DELTA_TIME
        velocity = velocity * VELOCITY_DECAY
    
    position = position + 0.5 * (velocity + velocity_last) * DELTA_TIME
    
    a_line_last = a_line.copy()
    velocity_last = velocity.copy()
    
    # === 更新绘图数据 ===
    if is_calibrated:
        current_time_plot = time.time() - start_time
        velocity_x_history.append(velocity[0])
        time_history.append(current_time_plot)
    
    # === 打印信息 ===
    if count % 20 == 0:
        if len(dt_samples) > 10:
            current_freq = 1.0 / np.mean(dt_samples[-20:])
        else:
            current_freq = measured_frequency
        
        status = "🔴 静止" if is_stationary else "🟢 运动"
        print(f"{status} | 频率: {current_freq:.1f} Hz | 线加速度: {accel_mag:.3f} m/s² | 角速度: {gyro_mag:.3f} rad/s")
        print(f"加速度向量: [{a_line[0]:6.3f}, {a_line[1]:6.3f}, {a_line[2]:6.3f}] m/s²")
        print(f"Position: [{position[0]:6.3f}, {position[1]:6.3f}, {position[2]:6.3f}] m")
        print(f"Velocity: [{velocity[0]:6.3f}, {velocity[1]:6.3f}, {velocity[2]:6.3f}] m/s\n")
    
    count += 1
    
    # === 更新图表 ===
    if is_calibrated and len(velocity_x_history) > 0:
        time_array = np.array(time_history)
        vel_array = np.array(velocity_x_history)
        
        line.set_data(time_array, vel_array)
        
        # 自动调整 X 轴范围（显示最近10秒）
        if len(time_history) > 0:
            current_time_plot = time_history[-1]
            x_min = max(0, current_time_plot - 10)
            x_max = current_time_plot + 0.5
            ax.set_xlim(x_min, x_max)
        
        # 自动调整 Y 轴范围
        if len(vel_array) > 10:
            y_min = min(vel_array[-100:]) - 0.1
            y_max = max(vel_array[-100:]) + 0.1
            y_range = y_max - y_min
            if y_range < 0.5:
                y_center = (y_min + y_max) / 2
                y_min = y_center - 0.25
                y_max = y_center + 0.25
            ax.set_ylim(y_min, y_max)
    
    return line,

# === 主循环（用于标定） ===
try:
    # 先完成标定
    while True:
        t0 = time.perf_counter()
        
        fbk = mobile.get_next_feedback(timeout_ms=500)
        
        if fbk is None:
            print("警告: 未收到反馈数据")
            continue
        
        # 获取 IMU 数据
        accel = fbk.accelerometer.flatten() if fbk.accelerometer is not None else None
        gyro = fbk.gyro.flatten() if fbk.gyro is not None else None
        orientation = fbk.orientation.flatten() if fbk.orientation is not None else None
        
        if accel is None or gyro is None or orientation is None:
            continue
        if len(accel) < 3 or len(gyro) < 3 or len(orientation) < 4:
            continue
        
        accel_x_calib, accel_y_calib, accel_z_calib = accel[0], accel[1], accel[2]
        gx, gy, gz = gyro[0], gyro[1], gyro[2]
        
        # 四元数转换 [w,x,y,z] -> [x,y,z,w]
        qw, qx, qy, qz = orientation[0], orientation[1], orientation[2], orientation[3]
        quaternion = np.array([qx, qy, qz, qw])
        
        # === 测量实际采样频率 ===
        current_time = time.perf_counter()
        if last_time is not None:
            dt_actual = current_time - last_time
            dt_samples.append(dt_actual)
            if len(dt_samples) > 100:
                dt_samples.pop(0)
        last_time = current_time
        
        # === 标定阶段 ===
        if not is_calibrated:
            if count < COUNT_NO_MOTION:
                gyro_samples.append([gx, gy, gz])
                # 收集原始加速度用于标定（世界坐标系）
                rot_calib = Rotation.from_quat(quaternion)
                R_calib = rot_calib.as_matrix()
                a_raw = np.array([accel_x_calib, accel_y_calib, accel_z_calib]) * K_ACCEL - BIAS_ACCEL
                a_world_calib = R_calib @ a_raw
                accel_samples.append(a_world_calib)
                
                count += 1
                if count % 20 == 0:
                    if len(dt_samples) > 10:
                        avg_dt = np.mean(dt_samples)
                        measured_frequency = 1.0 / avg_dt
                        print(f"标定进度: {count}/{COUNT_NO_MOTION} | 测量频率: {measured_frequency:.1f} Hz")
                    else:
                        print(f"标定进度: {count}/{COUNT_NO_MOTION}")
                continue
            else:
                # 陀螺仪零偏
                gyro_samples = np.array(gyro_samples)
                bias_gyro = np.mean(gyro_samples, axis=0)
                
                # 加速度零偏（世界坐标系，静止时应该接近0）
                accel_samples = np.array(accel_samples)
                bias_accel_measured = np.mean(accel_samples, axis=0)
                
                avg_dt = np.mean(dt_samples)
                measured_frequency = 1.0 / avg_dt
                
                print(f"\n=== 标定结果 ===")
                print(f"陀螺仪零偏: [{bias_gyro[0]:.4f}, {bias_gyro[1]:.4f}, {bias_gyro[2]:.4f}] rad/s")
                print(f"加速度零偏(世界坐标): [{bias_accel_measured[0]:.4f}, {bias_accel_measured[1]:.4f}, {bias_accel_measured[2]:.4f}] m/s²")
                print(f"零偏幅值: {np.linalg.norm(bias_accel_measured):.4f} m/s²")
                print(f"测量的实际采样频率: {measured_frequency:.2f} Hz")
                print(f"建议将 IMU_FREQUENCY 设置为: {int(measured_frequency)}")
                print("开始位置计算...\n")
                is_calibrated = True
                count = 0
                
                # 标定完成，启动绘图动画
                if plot_enabled:
                    print("✓ 启动实时绘图动画...\n")
                    ani = FuncAnimation(fig, update_plot, interval=UPDATE_INTERVAL, blit=True, cache_frame_data=False)
                    plt.show()  # 阻塞显示，动画会持续运行
                
                break  # 退出标定循环

except KeyboardInterrupt:
    print("\n程序被中断")
finally:
    if plot_enabled:
        plt.close('all')
    print("已断开连接")