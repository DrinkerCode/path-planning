"""
Visualization Module: Draw experiment results and performance comparison
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from typing import List, Tuple, Dict
from environment import GridMap


def plot_grid_map(ax: plt.Axes, grid_map: GridMap):
    """
    绘制网格地图
    
    Args:
        ax: matplotlib坐标轴
        grid_map: 网格地图
    """
    # 绘制障碍物
    for y in range(grid_map.grid_height):
        for x in range(grid_map.grid_width):
            if grid_map.grid[y][x] == 1:  # 静态障碍
                rect = Rectangle((x, y), 1, 1, color='black', alpha=0.7)
                ax.add_patch(rect)
            elif grid_map.grid[y][x] == 2:  # 动态障碍
                rect = Rectangle((x, y), 1, 1, color='yellow', alpha=0.7)
                ax.add_patch(rect)
    
    # 设置坐标轴
    ax.set_xlim(0, grid_map.grid_width)
    ax.set_ylim(0, grid_map.grid_height)
    ax.set_aspect('equal')
    ax.grid(True, linestyle='--', alpha=0.3)
    ax.set_xlabel('X (grid)')
    ax.set_ylabel('Y (grid)')


def plot_path(ax: plt.Axes, path: List[Tuple[int, int]], 
              color: str = 'blue', linestyle: str = '--',
              linewidth: float = 2.0, label: str = 'Path'):
    """
    绘制路径
    
    Args:
        ax: matplotlib坐标轴
        path: 路径点列表（网格坐标）
        color: 线条颜色
        linestyle: 线条样式
        linewidth: 线宽
        label: 图例标签
    """
    if not path:
        return
    
    x_coords = [p[0] + 0.5 for p in path]
    y_coords = [p[1] + 0.5 for p in path]
    
    ax.plot(x_coords, y_coords, color=color, linestyle=linestyle,
            linewidth=linewidth, label=label)


def plot_trajectory(ax: plt.Axes, trajectory: List[Tuple[float, float]],
                   color: str = 'blue', linewidth: float = 2.5,
                   label: str = 'Trajectory'):
    """
    绘制车辆轨迹
    
    Args:
        ax: matplotlib坐标轴
        trajectory: 轨迹点列表（世界坐标）
        color: 线条颜色
        linewidth: 线宽
        label: 图例标签
    """
    if not trajectory:
        return
    
    x_coords = [p[0] for p in trajectory]
    y_coords = [p[1] for p in trajectory]
    
    ax.plot(x_coords, y_coords, color=color, linewidth=linewidth, label=label)


def plot_start_goal(ax: plt.Axes, start: Tuple[float, float],
                   goal: Tuple[float, float]):
    """
    绘制起点和终点
    
    Args:
        ax: matplotlib坐标轴
        start: 起点坐标
        goal: 终点坐标
    """
    # 起点 - 蓝色三角形
    ax.plot(start[0], start[1], marker='^', color='blue', 
            markersize=15, label='Start', zorder=5)
    
    # 终点 - 绿色圆形
    ax.plot(goal[0], goal[1], marker='o', color='green', 
            markersize=15, label='Goal', zorder=5)


def visualize_single_experiment(grid_map: GridMap,
                                global_path: List[Tuple[int, int]],
                                trajectory: List[Tuple[float, float]],
                                start_world: Tuple[float, float],
                                goal_world: Tuple[float, float],
                                algorithm_name: str = "Hybrid A*+DWA",
                                save_path: str = None):
    """
    可视化单个实验结果
    
    Args:
        grid_map: 网格地图
        global_path: 全局路径
        trajectory: 实际轨迹
        start_world: 起点世界坐标
        goal_world: 终点世界坐标
        algorithm_name: 算法名称
        save_path: 保存路径（可选）
    """
    fig, ax = plt.subplots(1, 1, figsize=(12, 10))
    
    # 绘制地图
    plot_grid_map(ax, grid_map)
    
    # 绘制全局路径
    if global_path:
        plot_path(ax, global_path, color='blue', linestyle='--',
                 linewidth=2.0, label='Global Path (A*)')
    
    # 绘制实际轨迹
    if trajectory:
        plot_trajectory(ax, trajectory, color='red', linewidth=2.5,
                       label=f'Actual Trajectory ({algorithm_name})')
    
    # 绘制起点和终点
    plot_start_goal(ax, start_world, goal_world)
    
    ax.set_title(f'Path Planning Result - {algorithm_name}', fontsize=14, fontweight='bold')
    ax.legend(loc='best', fontsize=10)
    ax.grid(True, linestyle='--', alpha=0.3)
    
    plt.tight_layout()
    
    if save_path:
        plt.savefig(save_path, dpi=300, bbox_inches='tight')
        print(f"图像已保存到: {save_path}")
    
    plt.show()


def compare_two_algorithms(grid_map: GridMap,
                          result_traditional: dict,
                          result_improved: dict,
                          start_world: Tuple[float, float],
                          goal_world: Tuple[float, float],
                          save_path: str = None):
    """
    对比两种算法的结果
    
    Args:
        grid_map: 网格地图
        result_traditional: 传统A*+DWA结果
        result_improved: 改进A*+DWA结果
        start_world: 起点
        goal_world: 终点
        save_path: 保存路径
    """
    fig, axes = plt.subplots(1, 2, figsize=(20, 10))
    
    # 左图：传统A* + DWA
    ax1 = axes[0]
    plot_grid_map(ax1, grid_map)
    
    if result_traditional['global_path']:
        plot_path(ax1, result_traditional['global_path'], 
                 color='blue', linestyle='--', label='Global Path')
    
    if result_traditional['trajectory']:
        plot_trajectory(ax1, result_traditional['trajectory'],
                       color='red', label='Trajectory')
    
    plot_start_goal(ax1, start_world, goal_world)
    
    time_t = result_traditional['total_time']
    length_t = result_traditional.get('path_length', 0)
    ax1.set_title(f'Traditional A* + DWA\nTime: {time_t:.2f}s, Length: {length_t:.2f}m',
                 fontsize=12)
    ax1.legend(loc='best')
    ax1.grid(True, linestyle='--', alpha=0.3)
    
    # 右图：改进A* + DWA
    ax2 = axes[1]
    plot_grid_map(ax2, grid_map)
    
    if result_improved['global_path']:
        plot_path(ax2, result_improved['global_path'],
                 color='blue', linestyle='--', label='Global Path')
    
    if result_improved['trajectory']:
        plot_trajectory(ax2, result_improved['trajectory'],
                       color='green', label='Trajectory')
    
    plot_start_goal(ax2, start_world, goal_world)
    
    time_i = result_improved['total_time']
    length_i = result_improved.get('path_length', 0)
    ax2.set_title(f'Improved A* + DWA\nTime: {time_i:.2f}s, Length: {length_i:.2f}m',
                 fontsize=12)
    ax2.legend(loc='best')
    ax2.grid(True, linestyle='--', alpha=0.3)
    
    plt.suptitle('Algorithm Comparison', fontsize=16, fontweight='bold', y=1.02)
    plt.tight_layout()
    
    if save_path:
        plt.savefig(save_path, dpi=300, bbox_inches='tight')
        print(f"对比图已保存到: {save_path}")
    
    plt.show()


def plot_performance_comparison(results_dict: Dict[str, dict],
                               save_path: str = None):
    """
    绘制性能对比雷达图（论文图14）
    
    Args:
        results_dict: 结果字典 {'scene_name': {'traditional': {...}, 'improved': {...}}}
        save_path: 保存路径
    """
    scenes = list(results_dict.keys())
    
    # 提取数据
    traditional_times = []
    improved_times = []
    traditional_lengths = []
    improved_lengths = []
    
    for scene in scenes:
        data = results_dict[scene]
        if 'traditional' in data and data['traditional']['success']:
            traditional_times.append(data['traditional']['total_time'])
            traditional_lengths.append(data['traditional'].get('path_length', 0))
        
        if 'improved' in data and data['improved']['success']:
            improved_times.append(data['improved']['total_time'])
            improved_lengths.append(data['improved'].get('path_length', 0))
    
    # 归一化数据用于雷达图
    if traditional_times and improved_times:
        max_time = max(max(traditional_times), max(improved_times))
        max_length = max(max(traditional_lengths), max(improved_lengths))
        
        traditional_norm = [t/max_time for t in traditional_times]
        improved_norm = [t/max_time for t in improved_times]
        
        # 计算平均性能
        avg_trad_time = np.mean(traditional_times)
        avg_imp_time = np.mean(improved_times)
        avg_trad_len = np.mean(traditional_lengths)
        avg_imp_len = np.mean(improved_lengths)
        
        # 创建柱状图对比
        fig, axes = plt.subplots(1, 2, figsize=(14, 6))
        
        # 时间对比
        x_pos = np.arange(len(scenes))
        width = 0.35
        
        bars1 = axes[0].bar(x_pos - width/2, traditional_times, width,
                           label='Traditional A*+DWA', color='salmon', alpha=0.8)
        bars2 = axes[0].bar(x_pos + width/2, improved_times, width,
                           label='Improved A*+DWA', color='steelblue', alpha=0.8)
        
        axes[0].set_xlabel('Scenarios', fontsize=12)
        axes[0].set_ylabel('Time (seconds)', fontsize=12)
        axes[0].set_title('Running Time Comparison', fontsize=14, fontweight='bold')
        axes[0].set_xticks(x_pos)
        axes[0].set_xticklabels([f'S{i+1}' for i in range(len(scenes))], rotation=45)
        axes[0].legend()
        axes[0].grid(axis='y', alpha=0.3)
        
        # 添加数值标签
        for bar in bars1:
            height = bar.get_height()
            axes[0].text(bar.get_x() + bar.get_width()/2., height,
                        f'{height:.1f}', ha='center', va='bottom', fontsize=8)
        for bar in bars2:
            height = bar.get_height()
            axes[0].text(bar.get_x() + bar.get_width()/2., height,
                        f'{height:.1f}', ha='center', va='bottom', fontsize=8)
        
        # 路径长度对比
        bars3 = axes[1].bar(x_pos - width/2, traditional_lengths, width,
                           label='Traditional A*+DWA', color='salmon', alpha=0.8)
        bars4 = axes[1].bar(x_pos + width/2, improved_lengths, width,
                           label='Improved A*+DWA', color='steelblue', alpha=0.8)
        
        axes[1].set_xlabel('Scenarios', fontsize=12)
        axes[1].set_ylabel('Path Length (meters)', fontsize=12)
        axes[1].set_title('Path Length Comparison', fontsize=14, fontweight='bold')
        axes[1].set_xticks(x_pos)
        axes[1].set_xticklabels([f'S{i+1}' for i in range(len(scenes))], rotation=45)
        axes[1].legend()
        axes[1].grid(axis='y', alpha=0.3)
        
        # 添加数值标签
        for bar in bars3:
            height = bar.get_height()
            axes[1].text(bar.get_x() + bar.get_width()/2., height,
                        f'{height:.1f}', ha='center', va='bottom', fontsize=8)
        for bar in bars4:
            height = bar.get_height()
            axes[1].text(bar.get_x() + bar.get_width()/2., height,
                        f'{height:.1f}', ha='center', va='bottom', fontsize=8)
        
        plt.suptitle('Performance Comparison: Traditional vs Improved Algorithm',
                    fontsize=16, fontweight='bold', y=1.02)
        plt.tight_layout()
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"性能对比图已保存到: {save_path}")
        
        plt.show()
        
        # 打印统计信息
        print("\n" + "="*60)
        print("性能对比统计")
        print("="*60)
        print(f"{'指标':<20} {'传统A*+DWA':<15} {'改进A*+DWA':<15} {'提升':<10}")
        print("-"*60)
        
        time_improvement = ((avg_trad_time - avg_imp_time) / avg_trad_time * 100)
        length_improvement = ((avg_trad_len - avg_imp_len) / avg_trad_len * 100)
        
        print(f"{'平均运行时间(s)':<20} {avg_trad_time:<15.2f} {avg_imp_time:<15.2f} {time_improvement:<9.2f}%")
        print(f"{'平均路径长度(m)':<20} {avg_trad_len:<15.2f} {avg_imp_len:<15.2f} {length_improvement:<9.2f}%")
        print("="*60)


def plot_dynamic_obstacle_evolution(grid_map: GridMap,
                                   trajectory: List[Tuple[float, float]],
                                   dynamic_positions: List[Tuple[int, int]],
                                   start_world: Tuple[float, float],
                                   goal_world: Tuple[float, float],
                                   save_path: str = None):
    """
    可视化动态障碍物场景的演化过程
    
    Args:
        grid_map: 网格地图
        trajectory: 车辆轨迹
        dynamic_positions: 动态障碍物位置历史
        start_world: 起点
        goal_world: 终点
        save_path: 保存路径
    """
    fig, ax = plt.subplots(1, 1, figsize=(12, 10))
    
    # 绘制静态地图
    plot_grid_map(ax, grid_map)
    
    # 绘制轨迹
    if trajectory:
        plot_trajectory(ax, trajectory, color='red', linewidth=2.5,
                       label='Vehicle Trajectory')
    
    # 绘制动态障碍物路径
    if dynamic_positions:
        dyn_x = [p[0] + 0.5 for p in dynamic_positions]
        dyn_y = [p[1] + 0.5 for p in dynamic_positions]
        ax.plot(dyn_x, dyn_y, 'y-', linewidth=3, label='Dynamic Obstacle Path',
               marker='s', markersize=8)
    
    # 绘制起点和终点
    plot_start_goal(ax, start_world, goal_world)
    
    ax.set_title('Dynamic Obstacle Avoidance', fontsize=14, fontweight='bold')
    ax.legend(loc='best', fontsize=10)
    ax.grid(True, linestyle='--', alpha=0.3)
    
    plt.tight_layout()
    
    if save_path:
        plt.savefig(save_path, dpi=300, bbox_inches='tight')
        print(f"动态场景图已保存到: {save_path}")
    
    plt.show()
