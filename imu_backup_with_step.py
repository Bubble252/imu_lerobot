#!/usr/bin/env python
# coding:UTF-8
"""
基于 `imu_backup.py` 的拷贝，额外加入“单步（step）限制”算法参考自 `imu_ble_position_plot.py`。

行为：
- 除了 `imu_backup.py` 的全部功能外，新增一个每步最大位移限制（MAX_EE_STEP_M），
  在位置积分时对单帧的位移向量进行缩放，避免单步跳变过大。
- 该文件保留原有的ZUPT、滤波、绘图和BLE接收逻辑。

用途：当上位机直接把IMU位置作为机械臂目标时，可防止超大瞬时目标跳变。
"""
import asyncio
import bleak
import numpy as np
from scipy.spatial.transform import Rotation
import time
from imu_filters import LowPassFilter, MedianFilter
import matplotlib.pyplot as plt
import zmq
import json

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

# === 单步(step)限制参数（来自 imu_ble_position_plot.py 的思路） ===
MAX_EE_STEP_M = 0.02  # 最大单步位移：0.02 m (20 mm)
ENABLE_STEP_LIMIT = True  # 是否启用单步位移限制

# === ZeroMQ通信控制 ===
ENABLE_ZEROMQ = False  # 是否启用ZeroMQ发送数据到机械臂
BASE_OFFSET = np.array([0.202, 0.0, 0.176])  # 基座在世界坐标系下的位置偏移 (m)

# === ZeroMQ配置 ===
zmq_context = None
zmq_socket = None
if ENABLE_ZEROMQ:
    zmq_context = zmq.Context()
    zmq_socket = zmq_context.socket(zmq.PUB)
    zmq_socket.bind("tcp://*:5555")
    print("ZeroMQ发布者已启动,端口: 5555")
    time.sleep(0.5)
else:
    print("ZeroMQ已禁用")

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

median_velocity_x = MedianFilter(window_size=5)
median_velocity_y = MedianFilter(window_size=5)
median_velocity_z = MedianFilter(window_size=5)

# 低通滤波器（用于加速度原始数据）
lpf_accel_x = LowPassFilter(alpha=0.1)
lpf_accel_x_second = LowPassFilter(alpha=0.2)
lpf_accel_y = LowPassFilter(alpha=0.1)
lpf_accel_z = LowPassFilter(alpha=0.1)

lpf_velocity_x = LowPassFilter(alpha=0.1)
lpf_velocity_y = LowPassFilter(alpha=0.1)
lpf_velocity_z = LowPassFilter(alpha=0.1)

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
data_count2 = 0  # 用于步长限制调试输出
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
    """处理20字节IMU数据包。此函数基于原始 `imu_backup.py` 实现，
    在位置积分处加入单步位移限制。
    """
    global calibration_count, is_calibrated, data_count, data_count2, start_time
    global position, velocity, acceleration_last, velocity_last
    global is_stationary, stationary_count
    global bias_gyro, bias_accel
    global velocity_x_history, time_history

    # 只处理0x61类型的数据（加速度+角速度+角度）
    if Bytes[1] != 0x61:
        return

    def getSignInt16(num):
        if num >= pow(2, 15):
            num -= pow(2, 16)
        return num

    Ax = getSignInt16(Bytes[3] << 8 | Bytes[2]) / 32768 * 16
    Ay = getSignInt16(Bytes[5] << 8 | Bytes[4]) / 32768 * 16
    Az = getSignInt16(Bytes[7] << 8 | Bytes[6]) / 32768 * 16

    Gx = getSignInt16(Bytes[9] << 8 | Bytes[8]) / 32768 * 2000 * (np.pi / 180)
    Gy = getSignInt16(Bytes[11] << 8 | Bytes[10]) / 32768 * 2000 * (np.pi / 180)
    Gz = getSignInt16(Bytes[13] << 8 | Bytes[12]) / 32768 * 2000 * (np.pi / 180)

    AngX = getSignInt16(Bytes[15] << 8 | Bytes[14]) / 32768 * 180
    AngY = getSignInt16(Bytes[17] << 8 | Bytes[16]) / 32768 * 180
    AngZ = getSignInt16(Bytes[19] << 8 | Bytes[18]) / 32768 * 180

    accel_raw = np.array([Ax, Ay, Az])
    gyro_raw = np.array([Gx, Gy, Gz])
    euler_angles = np.array([AngX, AngY, AngZ])

    # === 标定阶段（简化，保持原逻辑） ===
    global bias_accel_real
    if not is_calibrated:
        # 直接使用手动零偏，兼容原脚本行为
        print("\n=== 使用手动零偏（复用 imu_backup.py 行为） ===")
        is_calibrated = True
        start_time = time.time()
        return

    accel = (accel_raw - bias_accel) * K_ACCEL
    gyro = (gyro_raw - bias_gyro) * K_GYRO

    roll_rad = euler_angles[0] * np.pi / 180
    pitch_rad = euler_angles[1] * np.pi / 180
    yaw_rad = euler_angles[2] * np.pi / 180

    rot = Rotation.from_euler('xyz', [roll_rad, pitch_rad, yaw_rad])
    R = rot.as_matrix()

    accel_world = R @ accel
    gravity_world = np.array([0.0, 0.0, 1.0])
    accel_world = accel_world - gravity_world
    accel_world = accel_world * 9.8
    accel_world_raw = accel_world.copy()

    accel_world[0] = median_accel_x.update(accel_world[0])
    accel_world[1] = median_accel_y.update(accel_world[1])
    accel_world[2] = median_accel_z.update(accel_world[2])

    accel_world[0] = lpf_accel_x.update(accel_world[0])
    accel_world[1] = lpf_accel_y.update(accel_world[1])
    accel_world[2] = lpf_accel_z.update(accel_world[2])

    accel_mag = np.linalg.norm(accel_world)
    gyro_mag = np.linalg.norm(gyro)

    accel_magnitude_buffer.append(accel_mag)
    gyro_magnitude_buffer.append(gyro_mag)
    if len(accel_magnitude_buffer) > ZUPT_WINDOW:
        accel_magnitude_buffer.pop(0)
    if len(gyro_magnitude_buffer) > ZUPT_WINDOW:
        gyro_magnitude_buffer.pop(0)

    if len(accel_magnitude_buffer) >= ZUPT_WINDOW:
        avg_accel = np.mean(accel_magnitude_buffer)
        avg_gyro = np.mean(gyro_magnitude_buffer)
        if avg_accel < ACCEL_THRESHOLD and avg_gyro < GYRO_THRESHOLD:
            is_stationary = True
            stationary_count += 1
        else:
            is_stationary = False
            stationary_count = 0

    accel_world = accel_world - bias_accel_real

    # === 速度和位置积分（在此处添加单步限制） ===
    global ENABLE_STEP_LIMIT, MAX_EE_STEP_M
    if is_stationary:
        velocity = velocity * 0.4
        if stationary_count > 6:
            velocity = np.array([0.0, 0.0, 0.0])
    else:
        velocity += 0.5 * (accel_world + acceleration_last) * DELTA_TIME
        velocity *= VELOCITY_DECAY
        velocity_mag = np.linalg.norm(velocity)
        if velocity_mag < 0.001:
            velocity = np.array([0.0, 0.0, 0.0])

    # 计算单步位移（梯形法）
    delta_pos = 0.5 * (velocity + velocity_last) * DELTA_TIME

    # 如果启用单步限制，则缩放 delta_pos 使其不超过 MAX_EE_STEP_M
    if ENABLE_STEP_LIMIT:
        step_size = np.linalg.norm(delta_pos)
        if step_size > MAX_EE_STEP_M and step_size > 0:
            delta_pos = delta_pos * (MAX_EE_STEP_M / step_size)
            print(f"应用单步限制: {step_size:.4f} -> {MAX_EE_STEP_M:.4f}")



    # 应用限制后的位移到位置上
    position += delta_pos

    # 更新上一时刻的值
    acceleration_last = accel_world.copy()
    velocity_last = velocity.copy()

    # === 更新绘图数据 ===
    current_time_plot = time.time() - start_time
    velocity_x_history.append(velocity[0])
    accel_x_history.append(accel_world[0])
    accel_x_raw_history.append(accel_world_raw[0])
    position_x_history.append(position[0])

    velocity_y_history.append(velocity[1])
    accel_y_history.append(accel_world[1])
    accel_y_raw_history.append(accel_world_raw[1])
    position_y_history.append(position[1])

    velocity_z_history.append(velocity[2])
    accel_z_history.append(accel_world[2])
    accel_z_raw_history.append(accel_world_raw[2])
    position_z_history.append(position[2])

    time_history.append(current_time_plot)

    # === 控制台显示（简化，保留关键调试输出） ===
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
        accel_world_before_gravity = R @ accel
        print(f"旋转后(未减重力): [{accel_world_before_gravity[0]:7.3f}, {accel_world_before_gravity[1]:7.3f}, {accel_world_before_gravity[2]:7.3f}] g")
        print(f"加速度(世界): [{accel_world[0]:7.3f}, {accel_world[1]:7.3f}, {accel_world[2]:7.3f}] m/s²")
        print(f"加速度幅值:   {accel_mag:.3f} m/s²")
        print(f"角速度幅值:   {gyro_mag:.3f} rad/s")
        print(f"速度(世界):   [{velocity[0]:7.4f}, {velocity[1]:7.4f}, {velocity[2]:7.4f}] m/s (幅值: {velocity_mag:.4f})")
        print(f"位置(世界):   [{position[0]:7.3f}, {position[1]:7.3f}, {position[2]:7.3f}] m")

    data_count2 += 1
    if data_count2 % 20 == 0:
        original_delta = 0.5 * (velocity + velocity_last) * DELTA_TIME
        print(f"原始位移: {np.linalg.norm(original_delta)*1000:.1f}mm, 限制后位移: {np.linalg.norm(delta_pos)*1000:.1f}mm")

    # === 通过ZeroMQ发送位置姿态数据 ===
    if ENABLE_ZEROMQ:
        try:
            # 当前目标位置：position + 基座偏移
            current_target_pos = position + BASE_OFFSET
            
            # 构造发送数据 - 格式与机械臂控制端一致
            zmq_data = {
                "position": [
                    float(current_target_pos[0]),
                    float(current_target_pos[1]),
                    float(current_target_pos[2]*0.5)
                ],
                "orientation": [
                    # float(np.deg2rad(euler_angles[0])),  # roll (弧度)
                    # float(np.deg2rad(euler_angles[1])),  # pitch (弧度)
                    # float(np.deg2rad(euler_angles[2]))   # yaw (弧度)
                    0,  0, 0
                ],
                "gripper": 0.0
            }
            
            # 发送JSON格式的数据
            zmq_socket.send_string(json.dumps(zmq_data))
            
        except Exception as e:
            print(f"ZeroMQ发送错误: {e}")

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
        print(f"ZUPT参数: 加速度阈值={ACCEL_THRESHOLD} m/s², 角速度阈值={GYRO_THRESHOLD} rad/s")
        print(f"步长限制: {'启用' if ENABLE_STEP_LIMIT else '禁用'}, 最大步长={MAX_EE_STEP_M*1000:.1f}mm\n")
        
        # 创建设备管理器
        device_manager = BLEDeviceManager(BLEDevice, adapter=adapter)
        
        # 连接并开始数据流
        try:
            await device_manager.connect_and_stream()
        except KeyboardInterrupt:
            print("\n\n程序被用户中断")
            device_manager.close()
    else:
        print("未找到BLE设备！")


if __name__ == '__main__':
    print("="*60)
    print("蓝牙IMU位置计算 - 带ZUPT算法 + 步长限制 + 退出时绘图")
    print("="*60)
    print()
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n正在停止数据采集...")
    finally:
        # 关闭ZeroMQ连接
        if ENABLE_ZEROMQ:
            print("\n关闭ZeroMQ连接...")
            if zmq_socket:
                zmq_socket.close()
            if zmq_context:
                zmq_context.term()
            print("已断开ZeroMQ")
        
        # 确保绘图函数被调用
        if plot_enabled and len(velocity_x_history) > 0:
            print("\n生成最终图表...")
            plot_final_results()
        
        print("\n已断开连接")
