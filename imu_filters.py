#!/usr/bin/env python
"""
IMU 数据滤波库
包含低通滤波、高通滤波、卡尔曼滤波等
"""
import numpy as np
from collections import deque


class LowPassFilter:
    """
    低通滤波器 - 去除高频噪声
    适用于：加速度计数据
    """
    def __init__(self, alpha=0.1):
        """
        alpha: 滤波系数 (0-1)
               - 接近0: 滤波更强，响应更慢
               - 接近1: 滤波更弱，响应更快
               推荐值: 0.1-0.3
        """
        self.alpha = alpha
        self.filtered_value = None
    
    def update(self, new_value):
        """更新滤波值"""
        if self.filtered_value is None:
            self.filtered_value = new_value
        else:
            self.filtered_value = self.alpha * new_value + (1 - self.alpha) * self.filtered_value
        return self.filtered_value
    
    def reset(self):
        """重置滤波器"""
        self.filtered_value = None


class HighPassFilter:
    """
    高通滤波器 - 去除低频漂移
    适用于：去除加速度计的重力偏置
    """
    def __init__(self, alpha=0.8):
        """
        alpha: 滤波系数 (0-1)
               - 接近0: 去除更多低频
               - 接近1: 保留更多低频
               推荐值: 0.8-0.95
        """
        self.alpha = alpha
        self.filtered_value = None
        self.last_input = None
    
    def update(self, new_value):
        """更新滤波值"""
        if self.filtered_value is None:
            self.filtered_value = np.zeros_like(new_value)
            self.last_input = new_value
            return self.filtered_value
        
        self.filtered_value = self.alpha * (self.filtered_value + new_value - self.last_input)
        self.last_input = new_value
        return self.filtered_value
    
    def reset(self):
        """重置滤波器"""
        self.filtered_value = None
        self.last_input = None


class MovingAverageFilter:
    """
    移动平均滤波器
    适用于：平滑所有传感器数据
    """
    def __init__(self, window_size=5):
        """
        window_size: 窗口大小
                    推荐值: 3-10
        """
        self.window_size = window_size
        self.buffer = deque(maxlen=window_size)
    
    def update(self, new_value):
        """更新滤波值"""
        self.buffer.append(new_value)
        return np.mean(self.buffer, axis=0)
    
    def reset(self):
        """重置滤波器"""
        self.buffer.clear()


class KalmanFilter1D:
    """
    一维卡尔曼滤波器
    适用于：速度估计、位置估计
    """
    def __init__(self, process_variance=1e-3, measurement_variance=1e-2, initial_value=0.0):
        """
        process_variance: 过程噪声方差（系统不确定性）
                         推荐值: 1e-5 到 1e-3
        measurement_variance: 测量噪声方差（传感器噪声）
                            推荐值: 1e-3 到 1e-1
        """
        self.process_variance = process_variance  # Q
        self.measurement_variance = measurement_variance  # R
        self.estimate = initial_value  # x
        self.error_covariance = 1.0  # P
    
    def update(self, measurement):
        """更新卡尔曼滤波"""
        # 预测
        prediction = self.estimate
        prediction_covariance = self.error_covariance + self.process_variance
        
        # 更新
        kalman_gain = prediction_covariance / (prediction_covariance + self.measurement_variance)
        self.estimate = prediction + kalman_gain * (measurement - prediction)
        self.error_covariance = (1 - kalman_gain) * prediction_covariance
        
        return self.estimate
    
    def reset(self, initial_value=0.0):
        """重置滤波器"""
        self.estimate = initial_value
        self.error_covariance = 1.0


class KalmanFilterVector:
    """
    向量卡尔曼滤波器（用于3D向量）
    适用于：速度向量、加速度向量
    """
    def __init__(self, dim=3, process_variance=1e-5, measurement_variance=1e-2):
        """
        dim: 向量维度（通常是3）
        process_variance: 过程噪声方差
        measurement_variance: 测量噪声方差
        """
        self.dim = dim
        self.filters = [KalmanFilter1D(process_variance, measurement_variance) for _ in range(dim)]
    
    def update(self, measurement):
        """更新滤波值（输入为numpy数组）"""
        result = np.array([self.filters[i].update(measurement[i]) for i in range(self.dim)])
        return result
    
    def reset(self):
        """重置滤波器"""
        for f in self.filters:
            f.reset()


class ComplementaryFilter:
    """
    互补滤波器 - 融合加速度计和陀螺仪
    适用于：姿态估计
    注：此版本简化，主要用于演示概念
    """
    def __init__(self, alpha=0.98):
        """
        alpha: 互补系数 (0-1)
               - 接近1: 更相信陀螺仪
               - 接近0: 更相信加速度计
               推荐值: 0.95-0.99
        """
        self.alpha = alpha
        self.angle = np.array([0.0, 0.0, 0.0])  # [roll, pitch, yaw]
    
    def update(self, gyro, accel, dt):
        """
        gyro: 陀螺仪角速度 [gx, gy, gz] (rad/s)
        accel: 加速度计 [ax, ay, az] (m/s²)
        dt: 时间间隔 (s)
        """
        # 从陀螺仪积分得到角度变化
        gyro_angle = self.angle + gyro * dt
        
        # 从加速度计计算角度（假设静止）
        accel_roll = np.arctan2(accel[1], accel[2])
        accel_pitch = np.arctan2(-accel[0], np.sqrt(accel[1]**2 + accel[2]**2))
        accel_angle = np.array([accel_roll, accel_pitch, 0.0])
        
        # 互补滤波融合
        self.angle = self.alpha * gyro_angle + (1 - self.alpha) * accel_angle
        
        return self.angle
    
    def reset(self):
        """重置滤波器"""
        self.angle = np.array([0.0, 0.0, 0.0])


class MedianFilter:
    """
    中值滤波器 - 去除脉冲噪声
    适用于：去除偶发的异常值
    """
    def __init__(self, window_size=5):
        """
        window_size: 窗口大小（建议使用奇数）
                    推荐值: 3-9
        """
        self.window_size = window_size
        self.buffer = deque(maxlen=window_size)
    
    def update(self, new_value):
        """更新滤波值"""
        self.buffer.append(new_value)
        if len(self.buffer) < 3:
            return new_value
        return np.median(self.buffer, axis=0)
    
    def reset(self):
        """重置滤波器"""
        self.buffer.clear()


class IMUFilterBank:
    """
    IMU 滤波器组 - 集成多种滤波器
    根据最佳实践配置
    """
    def __init__(self):
        # 加速度计滤波（低通 + 移动平均）
        self.accel_lowpass = LowPassFilter(alpha=0.2)  # 去除高频噪声
        self.accel_median = MedianFilter(window_size=3)  # 去除脉冲噪声
        
        # 陀螺仪滤波（低通）
        self.gyro_lowpass = LowPassFilter(alpha=0.3)
        
        # 线加速度滤波（去除重力后）
        self.linear_accel_kalman = KalmanFilterVector(
            dim=3,
            process_variance=1e-4,  # 系统噪声
            measurement_variance=5e-2  # 测量噪声
        )
        
        # 速度卡尔曼滤波
        self.velocity_kalman = KalmanFilterVector(
            dim=3,
            process_variance=1e-3,
            measurement_variance=1e-1
        )
        
        # 位置平滑（移动平均）
        self.position_mavg = MovingAverageFilter(window_size=3)
    
    def filter_accel(self, accel):
        """滤波加速度计数据"""
        # 先中值滤波去除脉冲噪声
        filtered = self.accel_median.update(accel)
        # 再低通滤波平滑
        filtered = self.accel_lowpass.update(filtered)
        return filtered
    
    def filter_gyro(self, gyro):
        """滤波陀螺仪数据"""
        return self.gyro_lowpass.update(gyro)
    
    def filter_linear_accel(self, linear_accel):
        """滤波线加速度"""
        return self.linear_accel_kalman.update(linear_accel)
    
    def filter_velocity(self, velocity):
        """滤波速度"""
        return self.velocity_kalman.update(velocity)
    
    def filter_position(self, position):
        """平滑位置"""
        return self.position_mavg.update(position)
    
    def reset_all(self):
        """重置所有滤波器"""
        self.accel_lowpass.reset()
        self.accel_median.reset()
        self.gyro_lowpass.reset()
        self.linear_accel_kalman.reset()
        self.velocity_kalman.reset()
        self.position_mavg.reset()


# === 使用示例 ===
if __name__ == "__main__":
    print("=== IMU 滤波器库测试 ===\n")
    
    # 创建滤波器组
    filters = IMUFilterBank()
    
    # 模拟噪声数据
    print("1. 测试低通滤波器（平滑噪声数据）")
    noisy_data = np.array([1.0, 1.2, 0.8, 1.1, 0.9, 1.0, 0.95])
    lpf = LowPassFilter(alpha=0.3)
    for i, data in enumerate(noisy_data):
        filtered = lpf.update(data)
        print(f"  原始: {data:.2f} -> 滤波后: {filtered:.2f}")
    
    print("\n2. 测试卡尔曼滤波器（平滑+预测）")
    kf = KalmanFilter1D(process_variance=1e-5, measurement_variance=1e-2)
    for i, data in enumerate(noisy_data):
        filtered = kf.update(data)
        print(f"  测量: {data:.2f} -> 估计: {filtered:.2f}")
    
    print("\n3. 测试移动平均滤波器")
    maf = MovingAverageFilter(window_size=3)
    for i, data in enumerate(noisy_data):
        filtered = maf.update(data)
        print(f"  原始: {data:.2f} -> 平均: {filtered:.2f}")
    
    print("\n滤波器库准备就绪！")