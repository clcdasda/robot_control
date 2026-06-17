# 机器人PID控制器算法复现

## 项目概述

本项目实现了经典的PID（比例-积分-微分）控制器算法，用于机器人位置控制。PID控制是工业控制和机器人领域最广泛使用的控制算法之一。

## 目录结构

```
robot_control/
├── README.md          # 项目说明
├── pid_controller.py  # PID控制器实现
├── robot_simulator.py # 机器人仿真环境
├── main.py            # 主程序入口
├── requirements.txt   # 依赖说明
└── results/           # 实验结果目录
    └── simulation_results.png
```

## 算法说明

### PID控制原理

PID控制器由比例（Proportional）、积分（Integral）、微分（Derivative）三部分组成：

\[ u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt} \]

其中：
- \( K_p \): 比例系数
- \( K_i \): 积分系数
- \( K_d \): 微分系数
- \( e(t) = r(t) - y(t) \): 误差信号

### 参数调整方法

- **Ziegler-Nichols 方法**：通过实验确定临界增益和临界周期
- **试凑法**：先调P，再调I，最后调D

## 运行说明

### 环境要求

- Python 3.6+
- numpy
- matplotlib

### 安装依赖

```bash
pip install -r requirements.txt
```

### 运行仿真

```bash
python main.py
```

## 实验结果

仿真结果展示了PID控制器在不同参数下的阶跃响应曲线，包括超调量、调节时间等性能指标。

## 参考资料

1. Astrom, K. J., & Hagglund, T. (1995). PID Controllers: Theory, Design, and Tuning.
2. Ogata, K. (2010). Modern Control Engineering. Prentice Hall.
3. 机器人控制技术课程讲义
