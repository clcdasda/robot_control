import numpy as np
import matplotlib.pyplot as plt
import matplotlib
import os
from pid_controller import PIDController
from robot_simulator import RobotSimulator

matplotlib.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'KaiTi']
matplotlib.rcParams['axes.unicode_minus'] = False

def run_simulation(Kp, Ki, Kd, target_position=1.0, simulation_time=5.0, dt=0.01):
    pid = PIDController(Kp, Ki, Kd)
    robot = RobotSimulator(mass=1.0, damping=0.5)
    
    time = []
    position = []
    velocity = []
    error = []
    control_output = []
    
    current_time = 0.0
    
    while current_time < simulation_time:
        current_error = target_position - robot.position
        
        force = pid.compute(current_error, dt)
        
        pos, vel = robot.step(force, dt)
        
        time.append(current_time)
        position.append(pos)
        velocity.append(vel)
        error.append(current_error)
        control_output.append(force)
        
        current_time += dt
    
    return time, position, velocity, error, control_output

def plot_results(time, position, velocity, error, control_output, target_position, params):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    
    axes[0, 0].plot(time, position, label='实际位置')
    axes[0, 0].axhline(target_position, color='r', linestyle='--', label='目标位置')
    axes[0, 0].set_xlabel('时间 (s)')
    axes[0, 0].set_ylabel('位置 (m)')
    axes[0, 0].set_title('位置响应')
    axes[0, 0].legend()
    axes[0, 0].grid(True)
    
    axes[0, 1].plot(time, velocity, label='速度')
    axes[0, 1].set_xlabel('时间 (s)')
    axes[0, 1].set_ylabel('速度 (m/s)')
    axes[0, 1].set_title('速度响应')
    axes[0, 1].legend()
    axes[0, 1].grid(True)
    
    axes[1, 0].plot(time, error, label='误差')
    axes[1, 0].set_xlabel('时间 (s)')
    axes[1, 0].set_ylabel('误差 (m)')
    axes[1, 0].set_title('误差变化')
    axes[1, 0].legend()
    axes[1, 0].grid(True)
    
    axes[1, 1].plot(time, control_output, label='控制输出')
    axes[1, 1].set_xlabel('时间 (s)')
    axes[1, 1].set_ylabel('力 (N)')
    axes[1, 1].set_title('控制输入')
    axes[1, 1].legend()
    axes[1, 1].grid(True)
    
    fig.suptitle(f'PID控制仿真结果 (Kp={params[0]}, Ki={params[1]}, Kd={params[2]})', fontsize=14)
    plt.tight_layout()
    
    os.makedirs('results', exist_ok=True)
    plt.savefig('results/simulation_results.png')
    plt.show()

def analyze_results(time, position, target_position):
    overshoot = max(position) - target_position
    overshoot_percent = (overshoot / target_position) * 100 if target_position != 0 else 0
    
    settling_time = 0.0
    tolerance = 0.02 * target_position
    for i, pos in enumerate(position):
        if abs(pos - target_position) < tolerance:
            settling_time = time[i]
            break
    
    steady_state_error = abs(position[-1] - target_position)
    
    print(f"超调量: {overshoot_percent:.2f}%")
    print(f"调节时间: {settling_time:.2f}s")
    print(f"稳态误差: {steady_state_error:.4f}m")
    
    return overshoot_percent, settling_time, steady_state_error

if __name__ == '__main__':
    print("PID控制器仿真程序")
    print("="*30)
    
    Kp = 2.0
    Ki = 0.5
    Kd = 0.1
    target_pos = 1.0
    
    print(f"PID参数: Kp={Kp}, Ki={Ki}, Kd={Kd}")
    print(f"目标位置: {target_pos}m")
    
    print("\n运行仿真...")
    time, position, velocity, error, control_output = run_simulation(Kp, Ki, Kd, target_pos)
    
    print("\n实验结果分析:")
    analyze_results(time, position, target_pos)
    
    print("\n生成结果图...")
    plot_results(time, position, velocity, error, control_output, target_pos, (Kp, Ki, Kd))
    
    print("\n仿真完成！结果已保存到 results/simulation_results.png")
