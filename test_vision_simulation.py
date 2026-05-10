#!/usr/bin/env python3
"""
视觉坐标模拟测试脚本
用于通过串口发送命令测试视觉模拟功能
"""

import serial
import time
import sys

def test_vision_simulation(port='COM3', baudrate=115200):
    """
    测试视觉坐标模拟功能
    
    参数:
        port: 串口端口 (Windows: COM3, Linux: /dev/ttyUSB0)
        baudrate: 波特率 (默认115200)
    """
    
    print("=== 视觉坐标模拟测试 ===")
    print(f"连接串口: {port}, 波特率: {baudrate}")
    
    try:
        # 打开串口
        ser = serial.Serial(port, baudrate, timeout=2)
        print("串口连接成功")
        
        # 等待系统启动
        time.sleep(3)
        
        # 读取系统启动信息
        print("\n=== 系统启动信息 ===")
        while ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print(line)
        
        # 发送help命令
        print("\n=== 发送help命令 ===")
        ser.write(b'help\r\n')
        time.sleep(1)
        while ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print(line)
        
        # 切换到自动模式
        print("\n=== 切换到自动模式 ===")
        ser.write(b'mode auto\r\n')
        time.sleep(1)
        while ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print(line)
        
        # 发送模拟视觉坐标
        print("\n=== 发送模拟视觉坐标 ===")
        test_coordinates = [
            (0.1, 2.9, 22.0),  # 你提到的测试坐标
            (0.5, 3.0, 23.0),  # 测试坐标2
            (1.0, 3.5, 25.0),  # 测试坐标3
        ]
        
        for i, (x, y, z) in enumerate(test_coordinates, 1):
            print(f"\n测试坐标 {i}: ({x}, {y}, {z}) cm")
            cmd = f"vision {x} {y} {z}\r\n"
            ser.write(cmd.encode())
            time.sleep(1)
            
            # 读取响应
            print("系统响应:")
            response_lines = []
            start_time = time.time()
            while time.time() - start_time < 5:  # 读取5秒内的响应
                if ser.in_waiting > 0:
                    line = ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        response_lines.append(line)
                        print(f"  {line}")
                time.sleep(0.1)
            
            # 检查是否触发了抓取流程
            if any("starting mission" in line for line in response_lines):
                print(f"✓ 坐标 {i} 成功触发抓取流程")
            else:
                print(f"✗ 坐标 {i} 未触发抓取流程")
            
            # 等待任务完成或超时
            print("等待任务完成...")
            time.sleep(30)  # 等待30秒让任务完成
        
        # 关闭串口
        ser.close()
        print("\n=== 测试完成 ===")
        
    except serial.SerialException as e:
        print(f"串口错误: {e}")
        print("请检查:")
        print("1. 串口端口是否正确")
        print("2. 串口是否被其他程序占用")
        print("3. 波特率设置是否正确")
        return False
    except Exception as e:
        print(f"其他错误: {e}")
        return False
    
    return True

def manual_test_instructions():
    """手动测试说明"""
    print("\n" + "="*60)
    print("手动测试说明")
    print("="*60)
    print("\n如果你没有Python环境，可以手动测试:")
    print("\n1. 使用串口终端工具连接:")
    print("   - 端口: COM3 (Windows) 或 /dev/ttyUSB0 (Linux)")
    print("   - 波特率: 115200")
    print("   - 数据位: 8")
    print("   - 停止位: 1")
    print("   - 校验: 无")
    
    print("\n2. 连接后，依次输入以下命令:")
    print("   help                    # 查看所有命令")
    print("   mode auto               # 切换到自动模式")
    print("   vision 0.1 2.9 22.0     # 发送模拟视觉坐标")
    
    print("\n3. 观察系统响应:")
    print("   - 应该看到: '[CMD] Simulating vision coordinates: Cam(0.1, 2.9, 22.0)cm'")
    print("   - 然后看到: '[Vision-SIM] 模拟视觉数据: Cam(0.1, 2.9, 22.0)cm'")
    print("   - 最后看到: '[I][UART] Auto mode: Box detected (simulated), starting mission'")
    
    print("\n4. 系统会自动开始抓取流程:")
    print("   - 阶段1: 移动到箱子上方")
    print("   - 阶段2: 抓取箱子")
    print("   - 阶段3: 回到初始位置")
    print("   - 阶段4: 移动到放置点")
    print("   - 阶段5: 释放箱子")
    
    print("\n5. 测试其他坐标:")
    print("   vision 0.5 3.0 23.0")
    print("   vision 1.0 3.5 25.0")

if __name__ == "__main__":
    # 检查命令行参数
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        # 默认端口
        port = 'COM3'  # Windows默认
        # port = '/dev/ttyUSB0'  # Linux默认
    
    print(f"使用串口: {port}")
    
    # 尝试自动测试
    success = test_vision_simulation(port)
    
    if not success:
        print("\n自动测试失败，请参考手动测试说明")
        manual_test_instructions()