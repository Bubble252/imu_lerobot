#!/usr/bin/env python
# coding:UTF-8
"""
测试坐标映射逻辑
验证从原始范围到目标范围的线性映射是否正确
"""
import numpy as np

def map_coordinates(x, y, z):
    """
    坐标映射函数
    
    原始范围: x=[0, 0.55], y=[-0.4, 0.4], z=[0, 0.3]
    目标范围: x=[0.22, 0.35], y=[-0.2, 0.2], z=[0.16, 0.36]
    """
    # 步骤1: 约束到原始范围
    x_raw = np.clip(x, 0.0, 0.55)
    y_raw = np.clip(y, -0.4, 0.4)
    z_raw = np.clip(z, 0.0, 0.3)
    
    # 步骤2: 线性映射到目标范围
    x_mapped = 0.22 + (x_raw - 0.0) / (0.55 - 0.0) * (0.35 - 0.22)
    y_mapped = -0.2 + (y_raw - (-0.4)) / (0.4 - (-0.4)) * (0.2 - (-0.2))
    z_mapped = 0.16 + (z_raw - 0.0) / (0.3 - 0.0) * (0.36 - 0.16)
    
    return x_mapped, y_mapped, z_mapped

# 测试用例
test_cases = [
    # (输入x, 输入y, 输入z, 描述)
    (0.0, 0.0, 0.0, "原点"),
    (0.55, 0.4, 0.3, "原始范围最大值"),
    (0.0, -0.4, 0.0, "原始范围最小值"),
    (0.275, 0.0, 0.15, "原始范围中点"),
    (0.1, 0.2, 0.25, "随机点1"),
    (-0.1, 0.5, -0.1, "超出范围（应被clip）"),
    (0.7, -0.5, 0.4, "超出范围（应被clip）"),
]

print("="*80)
print("坐标映射测试")
print("="*80)
print(f"原始范围: x=[0.00, 0.55], y=[-0.40, 0.40], z=[0.00, 0.30]")
print(f"目标范围: x=[0.22, 0.35], y=[-0.20, 0.20], z=[0.16, 0.36]")
print("="*80)

for x_in, y_in, z_in, desc in test_cases:
    x_out, y_out, z_out = map_coordinates(x_in, y_in, z_in)
    print(f"\n{desc}:")
    print(f"  输入: [{x_in:6.2f}, {y_in:6.2f}, {z_in:6.2f}]")
    print(f"  输出: [{x_out:6.3f}, {y_out:6.3f}, {z_out:6.3f}]")

# 验证边界情况
print("\n" + "="*80)
print("边界验证:")
print("="*80)

# 原始范围最小值应映射到目标范围最小值
x_min, y_min, z_min = map_coordinates(0.0, -0.4, 0.0)
print(f"原始最小值 → 目标最小值:")
print(f"  期望: [0.220, -0.200, 0.160]")
print(f"  实际: [{x_min:.3f}, {y_min:.3f}, {z_min:.3f}]")
print(f"  误差: [{abs(x_min-0.22):.6f}, {abs(y_min-(-0.2)):.6f}, {abs(z_min-0.16):.6f}]")

# 原始范围最大值应映射到目标范围最大值
x_max, y_max, z_max = map_coordinates(0.55, 0.4, 0.3)
print(f"\n原始最大值 → 目标最大值:")
print(f"  期望: [0.350, 0.200, 0.360]")
print(f"  实际: [{x_max:.3f}, {y_max:.3f}, {z_max:.3f}]")
print(f"  误差: [{abs(x_max-0.35):.6f}, {abs(y_max-0.2):.6f}, {abs(z_max-0.36):.6f}]")

# 原始范围中点应映射到目标范围中点
x_mid, y_mid, z_mid = map_coordinates(0.275, 0.0, 0.15)
target_x_mid = (0.22 + 0.35) / 2
target_y_mid = (-0.2 + 0.2) / 2
target_z_mid = (0.16 + 0.36) / 2
print(f"\n原始中点 → 目标中点:")
print(f"  期望: [{target_x_mid:.3f}, {target_y_mid:.3f}, {target_z_mid:.3f}]")
print(f"  实际: [{x_mid:.3f}, {y_mid:.3f}, {z_mid:.3f}]")
print(f"  误差: [{abs(x_mid-target_x_mid):.6f}, {abs(y_mid-target_y_mid):.6f}, {abs(z_mid-target_z_mid):.6f}]")

print("\n" + "="*80)
print("✓ 测试完成")
print("="*80)
