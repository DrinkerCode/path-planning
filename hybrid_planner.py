"""
Hybrid Algorithm Module: Integrates improved A* global planning with DWA local obstacle avoidance
Corresponds to Section 2.4 of the paper
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import time
import numpy as np
from typing import List, Tuple, Optional
from environment import GridMap, Vehicle
from improved_astar import improved_a_star, traditional_a_star
from dwa_planner import DWAPlanner


class HybridPlanner:
    """混合路径规划器：改进A* + DWA"""
    
    def __init__(self, grid_map: GridMap, use_improved_astar: bool = True):
        """
        初始化混合规划器
        
        Args:
            grid_map: 网格地图
            use_improved_astar: 是否使用改进A*（True）或传统A*（False）
        """
        self.grid_map = grid_map
        self.use_improved_astar = use_improved_astar
        self.dwa_planner = DWAPlanner(grid_map)
        
        # 跟踪参数
        self.lookahead_distance = 2.0  # 前视距离（米）
        self.goal_threshold = 0.5      # 到达目标的阈值（米）
    
    def get_global_path(self, start: Tuple[int, int], 
                       goal: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
        """
        获取全局路径
        
        Args:
            start: 起点网格坐标
            goal: 终点网格坐标
            
        Returns:
            全局路径列表
        """
        if self.use_improved_astar:
            return improved_a_star(self.grid_map, start, goal)
        else:
            return traditional_a_star(self.grid_map, start, goal)
    
    def find_nearest_path_point(self, vehicle: Vehicle, 
                                global_path: List[Tuple[int, int]],
                                current_index: int) -> Tuple[int, Optional[Tuple[float, float]]]:
        """
        Find the nearest lookahead point on the global path
        
        Args:
            vehicle: Current vehicle state
            global_path: Global path
            current_index: Current path index
            
        Returns:
            (target point index, target point world coordinates)
        """
        # Search forward from current index to avoid backtracking
        best_index = current_index
        min_dist = float('inf')
        
        for i in range(current_index, len(global_path)):
            gx, gy = global_path[i]
            wx, wy = self.grid_map.grid_to_world(gx, gy)
            
            dist = np.sqrt((vehicle.x - wx)**2 + (vehicle.y - wy)**2)
            
            # Find the first point beyond lookahead distance
            if dist >= self.lookahead_distance:
                return i, (wx, wy)
            
            if dist < min_dist:
                min_dist = dist
                best_index = i
        
        # If all points are within lookahead distance, return the last point
        if best_index < len(global_path):
            gx, gy = global_path[best_index]
            wx, wy = self.grid_map.grid_to_world(gx, gy)
            return best_index, (wx, wy)
        
        return best_index, None
    
    def execute_hybrid_planning(self, start_world: Tuple[float, float],
                                goal_world: Tuple[float, float],
                                max_time: float = 100.0,
                                dt: float = 0.1) -> dict:
        """
        执行混合路径规划
        
        Args:
            start_world: 起点世界坐标 (x, y)
            goal_world: 终点世界坐标 (x, y)
            max_time: 最大运行时间（秒）
            dt: 控制周期（秒）
            
        Returns:
            结果字典，包含路径、时间等信息
        """
        start_time = time.time()
        
        # 转换为网格坐标
        start_grid = self.grid_map.world_to_grid(start_world[0], start_world[1])
        goal_grid = self.grid_map.world_to_grid(goal_world[0], goal_world[1])
        
        # 1. 全局路径规划
        global_path = self.get_global_path(start_grid, goal_grid)
        
        if global_path is None:
            return {
                'success': False,
                'message': '无法找到全局路径',
                'total_time': time.time() - start_time,
                'trajectory': [],
                'global_path': []
            }
        
        # 将网格坐标路径转换为世界坐标（用于DWA引导）
        global_path_world = []
        for gx, gy in global_path:
            wx, wy = self.grid_map.grid_to_world(gx, gy)
            global_path_world.append((wx, wy))
        
        # 初始化车辆
        vehicle = Vehicle(start_world[0], start_world[1], theta=0.0)
        
        # 跟踪变量
        trajectory = [start_world]
        path_index = 0
        control_inputs = []
        vehicle_orientations = [0.0]  # Track orientations to detect circling
        
        # 2. 局部路径跟踪和避障
        elapsed_time = 0.0
        
        while elapsed_time < max_time:
            # 检查是否到达目标
            dist_to_goal = np.sqrt((vehicle.x - goal_world[0])**2 + 
                                   (vehicle.y - goal_world[1])**2)
            
            if dist_to_goal < self.goal_threshold:
                break
            
            # Find local target point
            path_index, local_goal = self.find_nearest_path_point(
                vehicle, global_path, path_index
            )
            
            if local_goal is None:
                # Reached end of global path, head directly to final goal
                local_goal = goal_world
            else:
                # Interpolate between current position and local goal for smoother tracking
                # This helps when global path has few waypoints (improved A*)
                gx, gy = local_goal
                # Check if we need intermediate points for obstacle avoidance
                dist_to_local = np.sqrt((vehicle.x - gx)**2 + (vehicle.y - gy)**2)
                if dist_to_local > 3.0:  # If target is far, create intermediate goal
                    # Move towards local goal but not all the way
                    angle = np.arctan2(gy - vehicle.y, gx - vehicle.x)
                    intermediate_dist = min(2.0, dist_to_local * 0.5)
                    local_goal = (vehicle.x + intermediate_dist * np.cos(angle),
                                 vehicle.y + intermediate_dist * np.sin(angle))
            
            # 3. DWA局部规划 - 传入全局路径和当前索引防止绕圈
            v, omega = self.dwa_planner.plan_local_path(vehicle, local_goal,
                                                        global_path_world,
                                                        path_index,
                                                        vehicle_orientations)
            
            # 更新车辆状态
            vehicle.update_state(v, omega, dt)
            
            # 记录朝向历史（用于DWA绕圈检测）
            vehicle_orientations.append(vehicle.theta)
            # Keep only recent history to save memory
            if len(vehicle_orientations) > 20:
                vehicle_orientations = vehicle_orientations[-20:]
            
            # 记录轨迹
            current_pos = (vehicle.x, vehicle.y)
            trajectory.append(current_pos)
            control_inputs.append((v, omega))
            
            # 更新时间
            elapsed_time = time.time() - start_time
        
        total_time = time.time() - start_time
        
        # 计算路径长度
        path_length = self._calculate_path_length(trajectory)
        
        return {
            'success': True,
            'message': '规划成功',
            'total_time': total_time,
            'path_length': path_length,
            'trajectory': trajectory,
            'global_path': global_path,
            'control_inputs': control_inputs
        }
    
    def _calculate_path_length(self, trajectory: List[Tuple[float, float]]) -> float:
        """计算轨迹总长度"""
        if len(trajectory) < 2:
            return 0.0
        
        total_length = 0.0
        for i in range(1, len(trajectory)):
            dx = trajectory[i][0] - trajectory[i-1][0]
            dy = trajectory[i][1] - trajectory[i-1][1]
            total_length += np.sqrt(dx**2 + dy**2)
        
        return total_length


def compare_algorithms(grid_map: GridMap, 
                      start: Tuple[float, float],
                      goal: Tuple[float, float]) -> dict:
    """
    对比传统A*+DWA和改进A*+DWA的性能
    
    Args:
        grid_map: 网格地图
        start: 起点世界坐标
        goal: 终点世界坐标
        
    Returns:
        对比结果字典
    """
    results = {}
    
    # Test traditional A* + DWA
    print("Testing traditional A* + DWA...")
    planner_traditional = HybridPlanner(grid_map, use_improved_astar=False)
    result_traditional = planner_traditional.execute_hybrid_planning(start, goal)
    results['traditional'] = result_traditional
    
    # Test improved A* + DWA
    print("Testing improved A* + DWA...")
    planner_improved = HybridPlanner(grid_map, use_improved_astar=True)
    result_improved = planner_improved.execute_hybrid_planning(start, goal)
    results['improved'] = result_improved
    
    # 计算性能提升
    if result_traditional['success'] and result_improved['success']:
        time_improvement = ((result_traditional['total_time'] - result_improved['total_time']) 
                           / result_traditional['total_time'] * 100)
        length_improvement = ((result_traditional['path_length'] - result_improved['path_length']) 
                             / result_traditional['path_length'] * 100)
        
        results['comparison'] = {
            'time_improvement_percent': time_improvement,
            'length_improvement_percent': length_improvement
        }
    
    return results
