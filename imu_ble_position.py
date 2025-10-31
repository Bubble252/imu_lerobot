#!/usr/bin/env python
# coding:UTF-8
"""
基于蓝牙IMU传感器(WT901BLE)的位置计算
结合ZUPT(零速度更新)算法抑制漂移
"""
import asyncio
import bleak
import numpy as np
from scipy.spatial.transform import Rotation
from collections import deque
import time
from imu_filters import LowPassFilter

# === 配置参数 ===
# 采样和计算频率
SAMPLE_FREQUENCY = 100  # Hz - IMU数据接收频率
DELTA_TIME = 1.0 / SAMPLE_FREQUENCY

# 标定参数
COUNT_CALIBRATION = 100  # 初始静止标定采样数

# ZUPT参数 - 零速度更新
ACCEL_THRESHOLD = 0.2    # m/s² - 加速度阈值，低于此值认为静止
GYRO_THRESHOLD = 0.15    # rad/s - 角速度阈值
ZUPT_WINDOW = 10         # 连续多少帧低于阈值才认为静止
VELOCITY_DECAY = 0.98    # 速度衰减系数（防止缓慢漂移）

# 传感器矫正参数（根据实际传感器调整）
K_ACCEL = np.array([1.0, 1.0, 1.0])
K_GYRO = np.array([1.0, 1.0, 1.0])

# === 全局变量 ===
# 扫描到的设备
BLEDevice = None

# 标定相关
is_calibrated = False
bias_gyro = np.array([0.0, 0.0, 0.0])
bias_accel = np.array([0.0, 0.0, 0.0])
gyro_samples = []
accel_samples = []
calibration_count = 0

# 低通滤波器（用于加速度原始数据）
lpf_accel_x = LowPassFilter(alpha=0.2)
lpf_accel_y = LowPassFilter(alpha=0.2)
lpf_accel_z = LowPassFilter(alpha=0.2)

# 数据缓冲区（用于累积BLE数据包）
TempBytes = []

# 运动状态
position = np.array([0.0, 0.0, 0.0])
velocity = np.array([0.0, 0.0, 0.0])
acceleration_last = np.array([0.0, 0.0, 0.0])
velocity_last = np.array([0.0, 0.0, 0.0])

# ZUPT检测
accel_magnitude_buffer = deque(maxlen=ZUPT_WINDOW)
gyro_magnitude_buffer = deque(maxlen=ZUPT_WINDOW)
is_stationary = False
stationary_count = 0

# 计数器
data_count = 0
start_time = None


# 扫描蓝牙设备
async def scan(adapter=None):
    global BLEDevice
    find = []
    print("正在搜索蓝牙设备......")
    try:
        scanner_kwargs = {"timeout": 20.0}
        if adapter:
            scanner_kwargs["adapter"] = adapter
            print(f"使用适配器: {adapter}")
        
        devices = await bleak.BleakScanner.discover(**scanner_kwargs)
        print("搜索结束")
        
        for d in devices:
            if d.name is not None and "WT" in d.name:
                find.append(d)
                print(f"找到设备: {d}")
        
        if len(find) == 0:
            print("未找到任何WT设备！")
        else:
            user_input = input("请输入要连接的MAC地址 (例如 DF:E9:1F:2C:BD:59)：")
            for d in devices:
                if d.address == user_input:
                    BLEDevice = d
                    break
    except Exception as ex:
        print("蓝牙搜索失败")
        print(ex)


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
    global calibration_count, is_calibrated, data_count, start_time
    global position, velocity, acceleration_last, velocity_last
    global is_stationary, stationary_count
    global bias_gyro, bias_accel, TempBytes
    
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
    
    # 只处理0x61类型的数据（加速度+角速度+角度）
    if Bytes[1] != 0x61:
        return
    
    # 解析加速度 (m/s²)
    def getSignInt16(num):
        if num >= pow(2, 15):
            num -= pow(2, 16)
        return num
    
    Ax = getSignInt16(Bytes[3] << 8 | Bytes[2]) / 32768 * 16
    Ay = getSignInt16(Bytes[5] << 8 | Bytes[4]) / 32768 * 16
    Az = getSignInt16(Bytes[7] << 8 | Bytes[6]) / 32768 * 16
    
    # 应用低通滤波到原始加速度数据
    # Ax = lpf_accel_x.update(Ax)
    # Ay = lpf_accel_y.update(Ay)
    # Az = lpf_accel_z.update(Az)
    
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
            
            bias_gyro = np.mean(gyro_samples_array, axis=0)
            
            # 加速度零偏：静止时，去除重力后应该为0
            # 计算平均加速度幅值，应该接近9.8 m/s²
            avg_accel = np.mean(accel_samples_array, axis=0)
            accel_magnitude = np.linalg.norm(avg_accel)
            
            print(f"\n=== 标定完成 ===")
            print(f"陀螺仪零偏: [{bias_gyro[0]:.4f}, {bias_gyro[1]:.4f}, {bias_gyro[2]:.4f}] rad/s")
            print(f"加速度平均值: [{avg_accel[0]:.3f}, {avg_accel[1]:.3f}, {avg_accel[2]:.3f}] m/s²")
            print(f"加速度幅值: {accel_magnitude:.3f} m/s² (理论值: 9.8)")
            print("开始位置计算...\n")
            
            is_calibrated = True
            start_time = time.time()
            return
    
    # === 数据矫正 ===
    accel = accel_raw * K_ACCEL
    gyro = (gyro_raw - bias_gyro) * K_GYRO
    
    # === 欧拉角转四元数转旋转矩阵 ===
    # 欧拉角顺序: Roll(X) -> Pitch(Y) -> Yaw(Z) (ZYX convention)
    roll_rad = euler_angles[0] * np.pi / 180
    pitch_rad = euler_angles[1] * np.pi / 180
    yaw_rad = euler_angles[2] * np.pi / 180
    
    # 使用scipy的欧拉角转换 (intrinsic ZYX)
    rot = Rotation.from_euler('zyx', [yaw_rad, pitch_rad, roll_rad])
    R = rot.as_matrix()
    
    # === 转换到世界坐标系并去除重力 ===
    accel_world = R @ accel
    
    # 去除重力（假设Z轴向上）
    accel_world[2] -= 1  # 重力加速度在这里是1 相当于9.8 m/s²
    
    # === ZUPT - 零速度检测 ===
    accel_mag = np.linalg.norm(accel_world)
    gyro_mag = np.linalg.norm(gyro)
    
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
        # 静止状态：逐渐衰减速度
        velocity = velocity * 0.8
        if stationary_count > 20:
            velocity = np.array([0.0, 0.0, 0.0])
    else:
        # 运动状态：梯形积分
        velocity = velocity + 0.5 * (accel_world + acceleration_last) * DELTA_TIME
        velocity = velocity * VELOCITY_DECAY  # 应用衰减系数
    
    # 位置积分
    position = position + 0.5 * (velocity + velocity_last) * DELTA_TIME
    
    # 更新上一时刻的值
    acceleration_last = accel_world.copy()
    velocity_last = velocity.copy()
    
    # === 数据显示 ===
    data_count += 1
    if data_count % 20 == 0:
        elapsed_time = time.time() - start_time if start_time else 0
        status = "🔴 静止" if is_stationary else "🟢 运动"
        
        print(f"\n{'='*60}")
        print(f"时间: {elapsed_time:.1f}s | {status} | 计数: {stationary_count}")
        print(f"{'='*60}")
        print(f"欧拉角 (度):  Roll={euler_angles[0]:7.2f}  Pitch={euler_angles[1]:7.2f}  Yaw={euler_angles[2]:7.2f}")
        print(f"加速度(世界): [{accel_world[0]:7.3f}, {accel_world[1]:7.3f}, {accel_world[2]:7.3f}] m/s²")
        print(f"加速度幅值:   {accel_mag:.3f} m/s²")
        print(f"角速度幅值:   {gyro_mag:.3f} rad/s")
        print(f"速度(世界):   [{velocity[0]:7.3f}, {velocity[1]:7.3f}, {velocity[2]:7.3f}] m/s")
        print(f"位置(世界):   [{position[0]:7.3f}, {position[1]:7.3f}, {position[2]:7.3f}] m")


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
            writer_characteristic = None
            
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
                print(f"请保持设备静止 {COUNT_CALIBRATION} 帧用于标定...\n")
                
                # 启动通知
                await client.start_notify(notify_characteristic.uuid, onDataReceived)
                
                # 保持连接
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
    
    # 方式一：广播搜索和连接蓝牙设备
    # await scan(adapter)
    
    # 方式二：指定MAC地址搜索并连接设备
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
    else:
        print("未找到BLE设备！")


if __name__ == '__main__':
    print("="*60)
    print("蓝牙IMU位置计算 - 带ZUPT算法")
    print("="*60)
    print()
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序退出")
    finally:
        print("\n已断开连接")
