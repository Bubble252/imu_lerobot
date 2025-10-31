#!/usr/bin/env python
# coding:UTF-8
"""
简单的蓝牙IMU速度可视化
只读取数据、计算velocity[0]并实时绘图
"""
import asyncio
import bleak
import numpy as np
from collections import deque
import time
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# === 配置参数 ===
DELTA_TIME = 0.01  # 采样间隔 100Hz

# === 全局变量 ===
BLEDevice = None

# 数据缓冲区
TempBytes = []

# 速度和加速度
velocity_x = 0.0
accel_x_last = 0.0

# 绘图数据
velocity_x_history = deque(maxlen=500)
time_history = deque(maxlen=500)
start_time = None
data_count = 0

# 创建图形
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
ax.set_ylim(-0.5, 0.5)
plt.tight_layout()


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


# 数据接收回调
def onDataReceived(sender, data):
    """处理BLE数据"""
    global TempBytes
    
    tempdata = bytes.fromhex(data.hex())
    for var in tempdata:
        TempBytes.append(var)
        
        # 检查帧头
        if len(TempBytes) == 1 and TempBytes[0] != 0x55:
            del TempBytes[0]
            continue
        
        # 检查帧类型
        if len(TempBytes) == 2 and TempBytes[1] != 0x61:
            del TempBytes[0]
            continue
        
        # 收集满20字节后处理
        if len(TempBytes) == 20:
            processIMUData(TempBytes)
            TempBytes.clear()


def processIMUData(Bytes):
    """处理IMU数据并计算速度"""
    global velocity_x, accel_x_last, start_time, data_count
    global velocity_x_history, time_history
    
    # 解析加速度
    def getSignInt16(num):
        if num >= pow(2, 15):
            num -= pow(2, 16)
        return num
    
    # 只读取X轴加速度
    Ax = getSignInt16(Bytes[3] << 8 | Bytes[2]) / 32768 * 16
    
    # 初始化时间
    if start_time is None:
        start_time = time.time()
        return
    
    # 简单梯形积分计算速度
    velocity_x += 0.5 * (Ax + accel_x_last) * DELTA_TIME
    accel_x_last = Ax
    
    # 添加轻微衰减防止漂移
    velocity_x *= 0.999
    
    # 更新绘图数据
    current_time = time.time() - start_time
    velocity_x_history.append(velocity_x)
    time_history.append(current_time)
    
    # 打印数据
    data_count += 1
    if data_count % 50 == 0:
        print(f"时间: {current_time:6.1f}s | 加速度X: {Ax:7.3f} m/s² | 速度X: {velocity_x:7.3f} m/s")


# 绘图更新函数
def update_plot(frame):
    """更新图表"""
    global ax, line
    
    if len(velocity_x_history) > 0:
        time_array = np.array(time_history)
        vel_array = np.array(velocity_x_history)
        
        line.set_data(time_array, vel_array)
        
        # 自动调整X轴（显示最近10秒）
        if len(time_history) > 0:
            current_time = time_history[-1]
            x_min = max(0, current_time - 10)
            x_max = current_time + 0.5
            ax.set_xlim(x_min, x_max)
        
        # 自动调整Y轴
        if len(vel_array) > 10:
            y_min = min(vel_array[-100:]) - 0.05
            y_max = max(vel_array[-100:]) + 0.05
            y_range = y_max - y_min
            if y_range < 0.2:
                y_center = (y_min + y_max) / 2
                y_min = y_center - 0.1
                y_max = y_center + 0.1
            ax.set_ylim(y_min, y_max)
    
    return line,


# BLE设备管理类
class BLEDeviceManager:
    def __init__(self, ble_device, adapter=None):
        self.ble_device = ble_device
        self.adapter = adapter
        self.client = None
        self.is_open = False
        self.writer_characteristic = None
        
        self.target_service_uuid = "0000ffe5-0000-1000-8000-00805f9a34fb"
        self.target_characteristic_uuid_read = "0000ffe4-0000-1000-8000-00805f9a34fb"
        self.target_characteristic_uuid_write = "0000ffe9-0000-1000-8000-00805f9a34fb"
    
    async def sendData(self, data):
        """发送数据"""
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
        """持续读取数据"""
        while self.is_open:
            await self.readReg(0x3A)
            await asyncio.sleep(0.1)
            await self.readReg(0x51)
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
            
            notify_characteristic = None
            
            for service in services:
                if service.uuid == self.target_service_uuid:
                    print(f"找到目标服务")
                    
                    for characteristic in service.characteristics:
                        if characteristic.uuid == self.target_characteristic_uuid_read:
                            notify_characteristic = characteristic
                        if characteristic.uuid == self.target_characteristic_uuid_write:
                            self.writer_characteristic = characteristic
                    
                    if notify_characteristic:
                        break
            
            # 启动数据读取
            if self.writer_characteristic:
                await asyncio.sleep(3)
                asyncio.create_task(self.sendDataTh())
            
            if notify_characteristic:
                print("开始接收数据并绘图...\n")
                
                await client.start_notify(notify_characteristic.uuid, onDataReceived)
                
                # 启动绘图
                plt.ion()
                ani = FuncAnimation(fig, update_plot, interval=50, blit=True, cache_frame_data=False)
                plt.show(block=False)
                
                # 保持连接
                try:
                    while self.is_open and plt.fignum_exists(fig.number):
                        await asyncio.sleep(0.1)
                        plt.pause(0.001)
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
    adapter = None
    
    await scanByMac("D1:77:C2:AD:5D:07", adapter)
    
    if BLEDevice is not None:
        print(f"\n已找到设备: {BLEDevice.name} ({BLEDevice.address})\n")
        
        device_manager = BLEDeviceManager(BLEDevice, adapter=adapter)
        
        try:
            await device_manager.connect_and_stream()
        except KeyboardInterrupt:
            print("\n程序被用户中断")
            device_manager.close()
    else:
        print("未找到BLE设备！")


if __name__ == '__main__':
    print("="*60)
    print("简单速度可视化")
    print("="*60)
    print()
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序退出")
    finally:
        plt.close('all')
        print("\n已断开连接")
