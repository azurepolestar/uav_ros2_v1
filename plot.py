import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# 读取CSV文件
df = pd.read_csv('./log.csv')

# 提取数据
time = df['time']
x1 = df['x1']
y1 = df['y1']
z1 = df['z1']
x2 = df['x2']
y2 = df['y2']
z2 = df['z2']

# 创建颜色映射
num_segments = len(time) // 2  # 每0.5秒一个段
colors = plt.cm.viridis(np.linspace(0, 1, num_segments + 1))  # 生成颜色

# 创建第一个窗口用于XY轨迹图
plt.figure(figsize=(10, 10))

# 绘制每个线段
for i in range(len(time) - 1):
    plt.plot(x1[i:i+2], y1[i:i+2], color=colors[int(i // 2)], linestyle='--', marker='x')  # 每0.5秒一段
    plt.plot(x2[i:i+2], y2[i:i+2], color=colors[int(i // 2)], marker='o')  # 每0.5秒一段
    plt.plot(np.array([x1[i+1], x2[i+1]]), np.array([y1[i+1], y2[i+1]]), color=colors[int(i // 2)], linestyle=':', marker='.')

plt.title('XY Trajectory')
plt.xlabel('X')
plt.ylabel('Y')
plt.axis('equal')  # 保持XY轴比例一致
plt.grid()

plt.show(block=False)  # 非阻塞显示第一个窗口

# 创建第二个窗口用于Z值随时间变化的折线图
plt.figure(figsize=(10, 5))

# 绘制每个线段
for i in range(len(time) - 1):
    plt.plot(time[i:i+2], z1[i:i+2], color=colors[int(i // 2)], linestyle='--', marker='x')  # 每0.5秒一段
    plt.plot(time[i:i+2], z2[i:i+2], color=colors[int(i // 2)], marker='o')  # 每0.5秒一段

plt.title('Z Value Over Time')
plt.xlabel('Time (s)')
plt.ylabel('Z')
plt.grid()

plt.show(block=False)  # 非阻塞显示第二个窗口

# 让程序保持运行，直到用户关闭窗口
plt.show()
