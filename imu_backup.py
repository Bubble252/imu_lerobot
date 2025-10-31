#!/usr/bin/env python
# coding:UTF-8
"""
基于蓝牙IMU传感器(WT901BLE)的位置计算 + 实时绘图
结合ZUPT(零速度更新)算法抑制漂移
实时显示velocity[0]的变化曲线
"""
import asyncio
import bleak
import numpy as np
from scipy.spatial.transform import Rotation
import time
from imu_filters import LowPassFilter, MedianFilter
import matplotlib.pyplot as plt

# === 配置参数 ===
# 采样和计算频率
SAMPLE_FREQUENCY = 100  # Hz - IMU数据接收频率
DELTA_TIME = 1.0 / SAMPLE_FREQUENCY

# 标定参数
COUNT_CALIBRATION = 100  # 初始化标定采样数(建议100-200),设为0跳过自动标定
MANUAL_CALIBRATION = True  # 手动设置零偏(False=自动标定)

# ZUPT参数 - 零速度更新
ACCEL_THRESHOLD = 0.21    # m/s² - 加速度阈值，低于此值认为静止
GYRO_THRESHOLD = 0.3     # rad/s - 角速度阈值(降低以更敏感)
ZUPT_WINDOW = 15         # 连续多少帧低于阈值才认为静止(增加以更稳定)
VELOCITY_DECAY = 1.0    # 速度衰减系数（增强衰减防止漂移）

ACCEL_DECAY = 0.95      # 加速度衰减系数（增强衰减防止漂移）
POSITION_RESET_THRESHOLD = 30  # 静止超过N帧后重置位置漂移

# 传感器矫正参数（根据实际传感器调整）
K_ACCEL = np.array([1.0, 1.0, 1.0])
K_GYRO = np.array([1.0, 1.0, 1.0])

# === 全局变量 ===
# 扫描到的设备
BLEDevice = None

# 标定相关
is_calibrated = False
# 手动设置零偏 - 根据实际测量填写
bias_gyro = np.array([0.0, 0.0, 0.0])  # 陀螺仪零偏 (rad/s)
bias_accel = np.array([0.0, 0.0, 0.0])  # 加速度零偏 (g) - 通常不需要

bias_accel_real = np.array([-0.09, -0.065, 0.15])  # 加速度真值零偏 (g) - 通常不需要
gyro_samples = []
accel_samples = []
calibration_count = 0

# 中值滤波器（用于去除脉冲噪声）
median_accel_x = MedianFilter(window_size=5)
median_accel_y = MedianFilter(window_size=5)
median_accel_z = MedianFilter(window_size=5)

# 低通滤波器（用于加速度原始数据）
lpf_accel_x = LowPassFilter(alpha=0.1)
lpf_accel_x_second = LowPassFilter(alpha=0.2)
lpf_accel_y = LowPassFilter(alpha=0.1)
lpf_accel_z = LowPassFilter(alpha=0.1)

lpf_velocity_x = LowPassFilter(alpha=0.1)

# 数据缓冲区（用于累积BLE数据包）
TempBytes = []

# 运动状态
position = np.array([0.0, 0.0, 0.0])
velocity = np.array([0.0, 0.0, 0.0])
acceleration_last = np.array([0.0, 0.0, 0.0])
velocity_last = np.array([0.0, 0.0, 0.0])

# ZUPT检测
accel_magnitude_buffer = []
gyro_magnitude_buffer = []
is_stationary = False
stationary_count = 0

# 计数器
data_count = 0
start_time = None

# === 绘图相关变量 ===
# 改为收集所有数据,退出时绘图
# X轴数据
velocity_x_history = []
accel_x_history = []  # 滤波后
accel_x_raw_history = []  # 未滤波
position_x_history = []

# Y轴数据
velocity_y_history = []
accel_y_history = []  # 滤波后
accel_y_raw_history = []  # 未滤波
position_y_history = []

# Z轴数据
velocity_z_history = []
accel_z_history = []  # 滤波后
accel_z_raw_history = []  # 未滤波
position_z_history = []

time_history = []
plot_enabled = True  # 是否启用绘图


# 指定MAC地址搜索
async def scanByMac(device_mac, adapter=None):
    global BLEDevice
    print("正在搜索蓝牙设备......")
    scanner_kwargs = {"timeout": 20}
    if adapter:
        scanner_kwargs["adapter"] = adapter
    
    try:
        BLEDevice = await bleak.BleakScanner.find_device_by_address(device_mac, **scanner_kwargs)
        if BLEDevice:
            print(f"找到设备: {BLEDevice}")
        else:
            print(f"未找到设备 {device_mac}")
    except Exception as ex:
        print(f"搜索设备出错: {ex}")


# 数据接收和处理回调
def onDataReceived(sender, data):
    """处理从BLE设备接收到的数据 - 使用累积缓冲区"""
    global TempBytes
    
    # 累积接收到的字节（关键修复！）
    tempdata = bytes.fromhex(data.hex())
    for var in tempdata:
        TempBytes.append(var)
        
        # 检查帧头
        if len(TempBytes) == 1 and TempBytes[0] != 0x55:
            del TempBytes[0]
            continue
        
        # 检查帧类型（只处理0x61类型的数据）
        if len(TempBytes) == 2 and (TempBytes[1] != 0x61 and TempBytes[1] != 0x71):
            del TempBytes[0]
            continue
        
        # 收集满20字节后处理
        if len(TempBytes) == 20:
            processIMUData(TempBytes)
            TempBytes.clear()


def processIMUData(Bytes):
    """处理完整的20字节IMU数据包"""
    global calibration_count, is_calibrated, data_count, start_time
    global position, velocity, acceleration_last, velocity_last
    global is_stationary, stationary_count
    global bias_gyro, bias_accel
    global velocity_x_history, time_history
    
    # 只处理0x61类型的数据（加速度+角速度+角度）
    if Bytes[1] != 0x61:
        return
    
    # 解析加速度 (g为单位, 需要转换为m/s²)
    def getSignInt16(num):
        if num >= pow(2, 15):
            num -= pow(2, 16)
        return num
    
    # 加速度原始值是以g为单位，范围±16g，需要保持g单位用于重力补偿
    Ax = getSignInt16(Bytes[3] << 8 | Bytes[2]) / 32768 * 16  # 单位: g
    Ay = getSignInt16(Bytes[5] << 8 | Bytes[4]) / 32768 * 16  # 单位: g
    Az = getSignInt16(Bytes[7] << 8 | Bytes[6]) / 32768 * 16  # 单位: g
    

    
    # 解析角速度 (rad/s)
    Gx = getSignInt16(Bytes[9] << 8 | Bytes[8]) / 32768 * 2000 * (np.pi / 180)
    Gy = getSignInt16(Bytes[11] << 8 | Bytes[10]) / 32768 * 2000 * (np.pi / 180)
    Gz = getSignInt16(Bytes[13] << 8 | Bytes[12]) / 32768 * 2000 * (np.pi / 180)
    
    # 解析欧拉角 (度)
    AngX = getSignInt16(Bytes[15] << 8 | Bytes[14]) / 32768 * 180
    AngY = getSignInt16(Bytes[17] << 8 | Bytes[16]) / 32768 * 180
    AngZ = getSignInt16(Bytes[19] << 8 | Bytes[18]) / 32768 * 180
    
    # 原始数据
    accel_raw = np.array([Ax, Ay, Az])
    gyro_raw = np.array([Gx, Gy, Gz])
    euler_angles = np.array([AngX, AngY, AngZ])  # Roll, Pitch, Yaw
    
    # === 标定阶段 ===
    if not is_calibrated:
        if MANUAL_CALIBRATION or COUNT_CALIBRATION == 0:
            # 跳过自动标定,使用手动设置的零偏
            print(f"\n=== 使用手动零偏 ===")
            print(f"陀螺仪零偏: [{bias_gyro[0]:.4f}, {bias_gyro[1]:.4f}, {bias_gyro[2]:.4f}] rad/s")
            print(f"加速度零偏: [{bias_accel[0]:.4f}, {bias_accel[1]:.4f}, {bias_accel[2]:.4f}] g")
            print("开始位置计算...\n")
            
            is_calibrated = True
            start_time = time.time()
            return
            
        if calibration_count < COUNT_CALIBRATION:
            gyro_samples.append(gyro_raw)
            accel_samples.append(accel_raw)
            calibration_count += 1
            
            if calibration_count % 20 == 0:
                print(f"标定进度: {calibration_count}/{COUNT_CALIBRATION}")
            return
        else:
            # 计算零偏
            gyro_samples_array = np.array(gyro_samples)
            accel_samples_array = np.array(accel_samples)
            
            # 陀螺仪零偏：直接取平均
            bias_gyro = np.mean(gyro_samples_array, axis=0)
            
            # 加速度零偏计算：
            # 静止时,传感器坐标系下的加速度测量值应该接近重力矢量
            # 但由于传感器可能有固有偏置,我们需要找出这个偏置
            # 方法：假设传感器放置时,重力主要沿着Z轴
            # 加速度零偏主要体现在X和Y轴的漂移
            avg_accel = np.mean(accel_samples_array, axis=0)
            accel_magnitude = np.linalg.norm(avg_accel)
            
            # 对于传感器坐标系的加速度零偏:
            # 理想情况下,静止时某个轴应该读取±1g(重力),其他轴应该为0
            # 这里我们暂时将零偏设为0,因为传感器的重力补偿会在后续的世界坐标系转换中处理
            bias_accel = np.array([0.0, 0.0, 0.0])
            
            print(f"\n=== 标定完成 ===")
            print(f"陀螺仪零偏: [{bias_gyro[0]:.4f}, {bias_gyro[1]:.4f}, {bias_gyro[2]:.4f}] rad/s")
            print(f"加速度测量值: [{avg_accel[0]:.3f}, {avg_accel[1]:.3f}, {avg_accel[2]:.3f}] g")
            print(f"加速度幅值: {accel_magnitude:.3f} g (理论值: 1.0)")
            print(f"加速度零偏: [{bias_accel[0]:.4f}, {bias_accel[1]:.4f}, {bias_accel[2]:.4f}] g (暂设为0)")
            print("重力将在世界坐标系转换后去除\n")
            print("开始位置计算...\n")
            
            is_calibrated = True
            start_time = time.time()
            return
    
    # === 数据矫正 ===
    accel = (accel_raw - bias_accel) * K_ACCEL  # 减去加速度零偏
    gyro = (gyro_raw - bias_gyro) * K_GYRO
    
    # === 欧拉角转旋转矩阵 ===
    # WT901BLE的欧拉角定义: Roll(X) Pitch(Y) Yaw(Z)
    # 尝试使用 XYZ 内旋顺序
    roll_rad = euler_angles[0] * np.pi / 180
    pitch_rad = euler_angles[1] * np.pi / 180
    yaw_rad = euler_angles[2] * np.pi / 180
    
    # 尝试不同的旋转顺序 - 使用XYZ
    rot = Rotation.from_euler('xyz', [roll_rad, pitch_rad, yaw_rad])
    R = rot.as_matrix()
    
    # === 转换到世界坐标系并去除重力 ===
    # 方法：先转到世界坐标系，然后减去世界坐标系的重力矢量 [0, 0, 1g]
    accel_world = R @ accel  # 单位仍是 g
    gravity_world = np.array([0.0, 0.0, 1.0])  # 世界坐标系中重力1g向下(+Z方向)
    accel_world = accel_world - gravity_world  # 去除重力, 单位: g
    
    # 转换为 m/s²
    accel_world = accel_world*9.8  # g to m/s²
    
    # 保存未滤波的加速度(用于对比绘图)
    accel_world_raw = accel_world.copy()

    # 先应用中值滤波器去除脉冲噪声
    accel_world[0] = median_accel_x.update(accel_world[0])
    accel_world[1] = median_accel_y.update(accel_world[1])
    accel_world[2] = median_accel_z.update(accel_world[2])

    # 再应用低通滤波器减少高频噪声
    accel_world[0] = lpf_accel_x.update(accel_world[0])
    # accel_world[0] = lpf_accel_x_second.update(accel_world[0])  # 二次低通滤波
    accel_world[1] = lpf_accel_y.update(accel_world[1])
    accel_world[2] = lpf_accel_z.update(accel_world[2])
    
    # === ZUPT - 零速度检测 ===
    accel_mag = np.linalg.norm(accel_world)
    gyro_mag = np.linalg.norm(gyro)
    
    accel_magnitude_buffer.append(accel_mag)
    gyro_magnitude_buffer.append(gyro_mag)
    
    # 保持缓冲区大小
    if len(accel_magnitude_buffer) > ZUPT_WINDOW:
        accel_magnitude_buffer.pop(0)
    if len(gyro_magnitude_buffer) > ZUPT_WINDOW:
        gyro_magnitude_buffer.pop(0)
    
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
    

    accel_world=accel_world-bias_accel_real
    # === 速度和位置积分 ===
    if is_stationary:
        # 静止状态：逐渐衰减速度
        velocity = velocity * 0.4
        if stationary_count > 6:
            velocity = np.array([0.0, 0.0, 0.0])
    else:
        # 运动状态：梯形积分(更精确)
        velocity += 0.5 * (accel_world + acceleration_last) * DELTA_TIME
        velocity *= VELOCITY_DECAY  # 应用衰减系数

        # 小速度阈值处理：避免微小漂移累积（降低阈值）
        velocity_mag = np.linalg.norm(velocity)
        if velocity_mag < 0.001:  # 速度小于0.001 m/s (1mm/s) 时清零
            velocity = np.array([0.0, 0.0, 0.0])
    

    # velocity[0] = lpf_velocity_x.update(velocity[0])  # 对X轴速度进行低通滤波
    # 位置积分(梯形法)
    position += 0.5 * (velocity + velocity_last) * DELTA_TIME

    # 更新上一时刻的值
    acceleration_last = accel_world.copy()
    velocity_last = velocity.copy()
    
    # === 更新绘图数据 ===
    current_time_plot = time.time() - start_time
    
    # X轴数据
    velocity_x_history.append(velocity[0])
    accel_x_history.append(accel_world[0])
    accel_x_raw_history.append(accel_world_raw[0])
    position_x_history.append(position[0])
    
    # Y轴数据
    velocity_y_history.append(velocity[1])
    accel_y_history.append(accel_world[1])
    accel_y_raw_history.append(accel_world_raw[1])
    position_y_history.append(position[1])
    
    # Z轴数据
    velocity_z_history.append(velocity[2])
    accel_z_history.append(accel_world[2])
    accel_z_raw_history.append(accel_world_raw[2])
    position_z_history.append(position[2])
    
    time_history.append(current_time_plot)
    
    # === 数据显示 ===
    data_count += 1
    if data_count % 20 == 0:
        elapsed_time = time.time() - start_time if start_time else 0
        status = "🔴 静止" if is_stationary else "🟢 运动"
        velocity_mag = np.linalg.norm(velocity)
        
        print(f"\n{'='*60}")
        print(f"时间: {elapsed_time:.1f}s | {status} | 静止计数: {stationary_count}")
        print(f"{'='*60}")
        print(f"欧拉角 (度):  Roll={euler_angles[0]:7.2f}  Pitch={euler_angles[1]:7.2f}  Yaw={euler_angles[2]:7.2f}")
        print(f"加速度(自身): [{accel[0]:7.3f}, {accel[1]:7.3f}, {accel[2]:7.3f}] g")
        
        # 调试：显示旋转后但未减重力的加速度
        accel_world_before_gravity = R @ accel
        print(f"旋转后(未减重力): [{accel_world_before_gravity[0]:7.3f}, {accel_world_before_gravity[1]:7.3f}, {accel_world_before_gravity[2]:7.3f}] g")
        
        print(f"加速度(世界): [{accel_world[0]:7.3f}, {accel_world[1]:7.3f}, {accel_world[2]:7.3f}] m/s²")
        print(f"加速度幅值:   {accel_mag:.3f} m/s²")
        print(f"角速度幅值:   {gyro_mag:.3f} rad/s")
        print(f"速度(世界):   [{velocity[0]:7.4f}, {velocity[1]:7.4f}, {velocity[2]:7.4f}] m/s (幅值: {velocity_mag:.4f})")
        print(f"位置(世界):   [{position[0]:7.3f}, {position[1]:7.3f}, {position[2]:7.3f}] m")



# 绘图函数 - 在程序结束时调用
def plot_final_results():
    """程序结束时绘制完整的加速度、速度和位置曲线 - 3轴完整显示"""
    if not plot_enabled or len(velocity_x_history) == 0:
        print("无数据可绘制")
        return
    
    print("\n正在生成图表...")
    plt.style.use('seaborn-v0_8-darkgrid')
    
    # 创建4行3列的子图布局 (4种数据类型 × 3个轴)
    fig, axes = plt.subplots(4, 3, figsize=(18, 16))
    
    # ========== 第一行：未滤波的加速度 ==========
    # X轴
    axes[0, 0].plot(time_history, accel_x_raw_history, 'orange', linewidth=1.0, alpha=0.7)
    axes[0, 0].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[0, 0].set_ylabel('Accel X (m/s²)', fontsize=10)
    axes[0, 0].set_title('Raw Acceleration - X', fontsize=11, fontweight='bold')
    axes[0, 0].grid(True, alpha=0.3)
    
    # Y轴
    axes[0, 1].plot(time_history, accel_y_raw_history, 'orange', linewidth=1.0, alpha=0.7)
    axes[0, 1].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[0, 1].set_ylabel('Accel Y (m/s²)', fontsize=10)
    axes[0, 1].set_title('Raw Acceleration - Y', fontsize=11, fontweight='bold')
    axes[0, 1].grid(True, alpha=0.3)
    
    # Z轴
    axes[0, 2].plot(time_history, accel_z_raw_history, 'orange', linewidth=1.0, alpha=0.7)
    axes[0, 2].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[0, 2].set_ylabel('Accel Z (m/s²)', fontsize=10)
    axes[0, 2].set_title('Raw Acceleration - Z', fontsize=11, fontweight='bold')
    axes[0, 2].grid(True, alpha=0.3)
    
    # ========== 第二行：滤波后的加速度 ==========
    # X轴
    axes[1, 0].plot(time_history, accel_x_history, 'g-', linewidth=1.5)
    axes[1, 0].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[1, 0].set_ylabel('Accel X (m/s²)', fontsize=10)
    axes[1, 0].set_title('Filtered Acceleration - X', fontsize=11, fontweight='bold')
    axes[1, 0].grid(True, alpha=0.3)
    
    # Y轴
    axes[1, 1].plot(time_history, accel_y_history, 'g-', linewidth=1.5)
    axes[1, 1].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[1, 1].set_ylabel('Accel Y (m/s²)', fontsize=10)
    axes[1, 1].set_title('Filtered Acceleration - Y', fontsize=11, fontweight='bold')
    axes[1, 1].grid(True, alpha=0.3)
    
    # Z轴
    axes[1, 2].plot(time_history, accel_z_history, 'g-', linewidth=1.5)
    axes[1, 2].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[1, 2].set_ylabel('Accel Z (m/s²)', fontsize=10)
    axes[1, 2].set_title('Filtered Acceleration - Z', fontsize=11, fontweight='bold')
    axes[1, 2].grid(True, alpha=0.3)
    
    # ========== 第三行：速度 ==========
    # X轴
    axes[2, 0].plot(time_history, velocity_x_history, 'b-', linewidth=1.5)
    axes[2, 0].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[2, 0].set_ylabel('Velocity X (m/s)', fontsize=10)
    axes[2, 0].set_title('Velocity - X', fontsize=11, fontweight='bold')
    axes[2, 0].grid(True, alpha=0.3)
    
    # Y轴
    axes[2, 1].plot(time_history, velocity_y_history, 'b-', linewidth=1.5)
    axes[2, 1].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[2, 1].set_ylabel('Velocity Y (m/s)', fontsize=10)
    axes[2, 1].set_title('Velocity - Y', fontsize=11, fontweight='bold')
    axes[2, 1].grid(True, alpha=0.3)
    
    # Z轴
    axes[2, 2].plot(time_history, velocity_z_history, 'b-', linewidth=1.5)
    axes[2, 2].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[2, 2].set_ylabel('Velocity Z (m/s)', fontsize=10)
    axes[2, 2].set_title('Velocity - Z', fontsize=11, fontweight='bold')
    axes[2, 2].grid(True, alpha=0.3)
    
    # ========== 第四行：位置 ==========
    # X轴
    axes[3, 0].plot(time_history, position_x_history, 'm-', linewidth=1.5)
    axes[3, 0].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[3, 0].set_xlabel('Time (s)', fontsize=10)
    axes[3, 0].set_ylabel('Position X (m)', fontsize=10)
    axes[3, 0].set_title('Position - X', fontsize=11, fontweight='bold')
    axes[3, 0].grid(True, alpha=0.3)
    
    # Y轴
    axes[3, 1].plot(time_history, position_y_history, 'm-', linewidth=1.5)
    axes[3, 1].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[3, 1].set_xlabel('Time (s)', fontsize=10)
    axes[3, 1].set_ylabel('Position Y (m)', fontsize=10)
    axes[3, 1].set_title('Position - Y', fontsize=11, fontweight='bold')
    axes[3, 1].grid(True, alpha=0.3)
    
    # Z轴
    axes[3, 2].plot(time_history, position_z_history, 'm-', linewidth=1.5)
    axes[3, 2].axhline(y=0, color='r', linestyle='--', alpha=0.3)
    axes[3, 2].set_xlabel('Time (s)', fontsize=10)
    axes[3, 2].set_ylabel('Position Z (m)', fontsize=10)
    axes[3, 2].set_title('Position - Z', fontsize=11, fontweight='bold')
    axes[3, 2].grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    print(f"✓ 图表已生成 (共 {len(velocity_x_history)} 个数据点, 3轴×4类数据)")
    print("关闭图表窗口以退出程序")
    plt.show()


# BLE设备管理类
class BLEDeviceManager:
    def __init__(self, ble_device, adapter=None):
        self.ble_device = ble_device
        self.adapter = adapter
        self.client = None
        self.is_open = False
        self.writer_characteristic = None
        
        # UUID常量
        self.target_service_uuid = "0000ffe5-0000-1000-8000-00805f9a34fb"
        self.target_characteristic_uuid_read = "0000ffe4-0000-1000-8000-00805f9a34fb"
        self.target_characteristic_uuid_write = "0000ffe9-0000-1000-8000-00805f9a34fb"
    
    async def sendData(self, data):
        """发送数据到BLE设备"""
        try:
            if self.client and self.client.is_connected and self.writer_characteristic is not None:
                await self.client.write_gatt_char(self.writer_characteristic.uuid, bytes(data))
        except Exception as ex:
            print(f"发送数据错误: {ex}")
    
    async def readReg(self, regAddr):
        """读取寄存器"""
        tempBytes = [0xff, 0xaa, 0x27, regAddr, 0]
        await self.sendData(tempBytes)
    
    async def sendDataTh(self):
        """持续发送读取命令"""
        while self.is_open:
            await self.readReg(0x3A)  # 读取磁场
            await asyncio.sleep(0.1)
            await self.readReg(0x51)  # 读取四元数
            await asyncio.sleep(0.1)
    
    async def connect_and_stream(self):
        """连接设备并开始数据流"""
        print("正在连接设备......")
        
        client_kwargs = {"timeout": 15}
        if self.adapter:
            client_kwargs["adapter"] = self.adapter
        
        async with bleak.BleakClient(self.ble_device, **client_kwargs) as client:
            self.client = client
            self.is_open = True
            
            print("匹配服务......")
            services = client.services
            print(f"找到服务")
            
            notify_characteristic = None
            
            for service in services:
                if service.uuid == self.target_service_uuid:
                    print(f"目标服务: {service}")
                    print("匹配特征......")
                    
                    for characteristic in service.characteristics:
                        if characteristic.uuid == self.target_characteristic_uuid_read:
                            notify_characteristic = characteristic
                            print(f"✓ 读取特征: {characteristic}")
                        if characteristic.uuid == self.target_characteristic_uuid_write:
                            self.writer_characteristic = characteristic
                            print(f"✓ 写入特征: {characteristic}")
                    
                    if notify_characteristic:
                        break
            
            # 启动数据读取任务
            if self.writer_characteristic:
                print("启动数据读取任务...")
                await asyncio.sleep(3)
                asyncio.create_task(self.sendDataTh())
            
            if notify_characteristic:
                print(f"\n开始接收数据...")
                if not MANUAL_CALIBRATION and COUNT_CALIBRATION > 0:
                    print(f"请保持设备静止 {COUNT_CALIBRATION} 帧用于标定...\n")
                else:
                    print(f"使用手动零偏，无需标定\n")
                
                # 启动通知
                await client.start_notify(notify_characteristic.uuid, onDataReceived)
                
                # 保持连接直到用户按Ctrl+C
                print("✓ 数据采集中... (按 Ctrl+C 停止并显示图表)\n")
                try:
                    while self.is_open:
                        await asyncio.sleep(1)
                except asyncio.CancelledError:
                    pass
                finally:
                    await client.stop_notify(notify_characteristic.uuid)
            else:
                print("未找到匹配的服务或特征")
    
    def close(self):
        """关闭设备"""
        self.is_open = False
        print("设备已关闭")


# 主函数
async def main():
    # Linux 适配器设置（可选）
    adapter = None  # 使用默认适配器
    # adapter = "hci0"  # 或指定具体适配器
    
    # 指定MAC地址搜索并连接设备
    await scanByMac("D1:77:C2:AD:5D:07", adapter)
    
    if BLEDevice is not None:
        print(f"\n已找到设备: {BLEDevice.name} ({BLEDevice.address})")
        print(f"采样频率设置: {SAMPLE_FREQUENCY} Hz")
        print(f"ZUPT参数: 加速度阈值={ACCEL_THRESHOLD} m/s², 角速度阈值={GYRO_THRESHOLD} rad/s\n")
        
        # 创建设备管理器
        device_manager = BLEDeviceManager(BLEDevice, adapter=adapter)
        
        # 连接并开始数据流
        try:
            await device_manager.connect_and_stream()
        except KeyboardInterrupt:
            print("\n\n程序被用户中断")
            device_manager.close()
        finally:
            # 显示最终图表
            if plot_enabled:
                plot_final_results()
    else:
        print("未找到BLE设备！")


if __name__ == '__main__':
    print("="*60)
    print("蓝牙IMU位置计算 - 带ZUPT算法 + 退出时绘图")
    print("="*60)
    print()
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n正在停止数据采集...")
    finally:
        print("\n已断开连接")
        # 最终绘图会在main()的finally块中调用