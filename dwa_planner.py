"""
DWA (Dynamic Window Approach) Algorithm Module: Implements local dynamic obstacle avoidance
Based on the vehicle kinematic model and velocity sampling strategy from Section 2.3 of the paper
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import numpy as np
from typing import List, Tuple, Optional
from environment import GridMap, Vehicle


class DWAPlanner:
    """动态窗口法路径规划器"""
    
    def __init__(self, grid_map: GridMap, dt: float = 0.1, 
                 predict_time: float = 2.0):
        """
        初始化DWA规划器
        
        Args:
            grid_map: 网格地图
            dt: 时间步长（秒）
            predict_time: 轨迹预测时间（秒）
        """
        self.grid_map = grid_map
        self.dt = dt
        self.predict_time = predict_time
        
        # 车辆运动学参数（论文2.3.2节）
        self.v_min = 0.0      # 最小线速度 (m/s)
        self.v_max = 2.0      # 最大线速度 (m/s)
        self.w_min = -0.394   # 最小角速度 (rad/s)
        self.w_max = 0.394    # 最大角速度 (rad/s)
        
        self.a_vmax = 0.2     # 最大线加速度 (m/s^2)
        self.a_wmax = 0.87    # 最大角加速度 (rad/s^2)
        
        # 速度采样分辨率
        self.v_resolution = 0.1   # 线速度分辨率
        self.w_resolution = 0.05  # 角速度分辨率
        
        # 评价函数权重（论文公式2.15）
        self.alpha = 0.8   # 航向角权重 (increased to prevent circling)
        self.beta = 1.2    # 障碍物距离权重 (increased for safety)
        self.gamma = 0.3   # 速度权重
        self.delta = 1.5   # 新增：进度权重（防止绕圈）
    
    def calculate_dynamic_window(self, vehicle: Vehicle) -> Tuple[float, float, float, float]:
        """
        Calculate dynamic window (paper formulas 2.10-2.13)
        
        Returns:
            (v_low, v_high, w_low, w_high): Velocity window boundaries
        """
        # 1. Vehicle speed limit Vm
        v_m_low = self.v_min
        v_m_high = self.v_max
        w_m_low = self.w_min
        w_m_high = self.w_max
        
        # 2. Acceleration limit Vd (paper formula 2.11)
        v_d_low = vehicle.v - self.a_vmax * self.dt
        v_d_high = vehicle.v + self.a_vmax * self.dt
        w_d_low = vehicle.omega - self.a_wmax * self.dt
        w_d_high = vehicle.omega + self.a_wmax * self.dt
        
        # Ensure minimum velocity window
        if vehicle.v == 0:
            v_d_low = 0.0
            v_d_high = max(self.a_vmax * self.dt, 0.2)  # At least allow some movement
        
        # 3. Environmental obstacle constraint Va (paper formula 2.12)
        v_a_high = self._calculate_obstacle_constraint(vehicle)
        w_a_high = self.w_max  # Simplified
        
        # Take intersection (paper formula 2.13)
        v_low = max(v_m_low, v_d_low)
        v_high = min(v_m_high, v_d_high, v_a_high)
        w_low = max(w_m_low, w_d_low)
        w_high = min(w_m_high, w_d_high, w_a_high)
        
        # Ensure valid window
        if v_low > v_high:
            v_high = max(v_low, 0.1)  # Allow minimum movement
        if w_low > w_high:
            w_high = w_low
        
        return v_low, v_high, w_low, w_high
    
    def _calculate_obstacle_constraint(self, vehicle: Vehicle) -> float:
        """
        Calculate velocity constraint based on obstacles
        
        Returns:
            Maximum safe linear velocity
        """
        min_dist = float('inf')
        
        # Search for obstacles in surrounding area
        search_range = 5  # Increased search range for better obstacle awareness
        gx, gy = self.grid_map.world_to_grid(vehicle.x, vehicle.y)
        
        for dx in range(-search_range, search_range + 1):
            for dy in range(-search_range, search_range + 1):
                nx, ny = gx + dx, gy + dy
                if self.grid_map.is_occupied(nx, ny):
                    wx, wy = self.grid_map.grid_to_world(nx, ny)
                    dist = np.sqrt((vehicle.x - wx)**2 + (vehicle.y - wy)**2)
                    min_dist = min(min_dist, dist)
        
        # Calculate maximum safe velocity based on distance
        # More lenient constraints to allow movement around obstacles
        if min_dist == float('inf'):
            # No obstacles found, allow full speed
            return self.v_max
        elif min_dist < 0.5:
            # Very close to obstacle, allow minimal speed to navigate around
            return 0.1
        else:
            # Calculate safe velocity - more aggressive to encourage movement
            safe_v = np.sqrt(2 * min_dist * self.a_vmax)
            return min(self.v_max, max(0.1, safe_v))
    
    def sample_velocities(self, v_low: float, v_high: float,
                         w_low: float, w_high: float) -> List[Tuple[float, float]]:
        """
        在动态窗口内采样速度组合（论文公式2.14）
        
        Returns:
            速度采样列表 [(v1, w1), (v2, w2), ...]
        """
        velocities = []
        
        v = v_low
        while v <= v_high:
            w = w_low
            while w <= w_high:
                velocities.append((v, w))
                w += self.w_resolution
            v += self.v_resolution
        
        return velocities
    
    def predict_trajectory(self, vehicle: Vehicle, v: float, 
                          omega: float) -> List[Tuple[float, float]]:
        """
        预测给定速度下的轨迹
        
        Args:
            vehicle: 当前车辆状态
            v: 线速度
            omega: 角速度
            
        Returns:
            轨迹点列表 [(x1,y1), (x2,y2), ...]
        """
        trajectory = []
        sim_vehicle = Vehicle(vehicle.x, vehicle.y, vehicle.theta)
        
        steps = int(self.predict_time / self.dt)
        for _ in range(steps):
            sim_vehicle.update_state(v, omega, self.dt)
            trajectory.append((sim_vehicle.x, sim_vehicle.y))
            
            # 检查是否碰撞
            gx, gy = self.grid_map.world_to_grid(sim_vehicle.x, sim_vehicle.y)
            if self.grid_map.is_occupied(gx, gy):
                break
        
        return trajectory
    
    def evaluate_trajectory(self, trajectory: List[Tuple[float, float]],
                           goal: Tuple[float, float],
                           v: float,
                           global_path=None,
                           current_path_idx=0,
                           previous_orientations=None) -> float:
        """
        Evaluate trajectory (paper formulas 2.15-2.17)
        
        Args:
            trajectory: Predicted trajectory
            goal: Goal point (x, y)
            v: Linear velocity
            global_path: Global path for better heading guidance
            current_path_idx: Current index in global path
            previous_orientations: History of vehicle orientations to detect circling
            
        Returns:
            Score (higher is better)
        """
        if not trajectory:
            return -float('inf')
        
        # 1. Heading evaluation - use lookahead strategy to avoid getting stuck
        last_x, last_y = trajectory[-1]
        
        # Look ahead MUCH further on global path to find clear targets
        target_x, target_y = goal  # Default to final goal
        found_clear_waypoint = False
        
        if global_path and len(global_path) > current_path_idx:
            # Try to find a reachable waypoint (look ahead up to 10 waypoints)
            for lookahead in range(0, min(10, len(global_path) - current_path_idx)):
                waypoint_idx = current_path_idx + lookahead
                if waypoint_idx < len(global_path):
                    wx, wy = global_path[waypoint_idx]
                    # Check if this waypoint and its surrounding area is clear
                    gx, gy = self.grid_map.world_to_grid(wx, wy)
                    is_clear = True
                    # Check larger area around waypoint
                    for dx in range(-2, 3):
                        for dy in range(-2, 3):
                            if self.grid_map.is_occupied(gx + dx, gy + dy):
                                is_clear = False
                                break
                        if not is_clear:
                            break
                    
                    if is_clear:
                        target_x, target_y = wx, wy
                        found_clear_waypoint = True
                        break
            
            # If no clear waypoint found, use the final goal as target
            if not found_clear_waypoint:
                target_x, target_y = goal
        
        angle_to_target = np.arctan2(target_y - last_y, target_x - last_x)
        
        # Calculate angle difference between trajectory end and target direction
        if len(trajectory) > 1:
            prev_x, prev_y = trajectory[-2]
            trajectory_angle = np.arctan2(last_y - prev_y, last_x - prev_x)
        else:
            trajectory_angle = 0
        
        delta_theta = abs(angle_to_target - trajectory_angle)
        # Normalize to [0, pi]
        delta_theta = min(delta_theta, 2 * np.pi - delta_theta)
        heading_score = np.pi - delta_theta
        
        # 2. Obstacle distance evaluation
        min_dist = float('inf')
        for i, (tx, ty) in enumerate(trajectory):
            gx, gy = self.grid_map.world_to_grid(tx, ty)
            for dx in range(-3, 4):
                for dy in range(-3, 4):
                    nx, ny = gx + dx, gy + dy
                    if self.grid_map.is_occupied(nx, ny):
                        ox, oy = self.grid_map.grid_to_world(nx, ny)
                        dist = np.sqrt((tx - ox)**2 + (ty - oy)**2)
                        if dist < min_dist:
                            min_dist = dist
        
        dist_threshold = 2.0
        if min_dist > dist_threshold:
            dist_score = dist_threshold
        elif min_dist < 0.3:
            dist_score = 0.0
        else:
            # Exponential penalty for close obstacles
            dist_score = min_dist * (min_dist / dist_threshold)
        
        # 3. Velocity evaluation
        if v < 0.05:
            velocity_score = 0.0
        else:
            velocity_score = v
        
        # 4. Progress evaluation - simplified to avoid breaking DWA
        progress_score = 0.0
        if global_path and len(global_path) > current_path_idx:
            target_x_path, target_y_path = global_path[current_path_idx]
            
            # Calculate progress toward next waypoint
            start_to_target = np.sqrt((target_x_path - trajectory[0][0])**2 + 
                                     (target_y_path - trajectory[0][1])**2)
            end_to_target = np.sqrt((target_x_path - trajectory[-1][0])**2 + 
                                   (target_y_path - trajectory[-1][1])**2)
            
            if start_to_target > 0:
                progress = (start_to_target - end_to_target) / start_to_target
                progress_score = max(-1.0, progress)
                
                # Moderate penalty for moving backward
                if progress_score < 0:
                    progress_score *= 2.0
            
            # Light circling detection: only penalize if vehicle has been moving
            if previous_orientations and len(previous_orientations) > 10 and v > 0.1:
                # Calculate total rotation in recent history
                recent_orientations = previous_orientations[-15:]
                if len(recent_orientations) >= 5:
                    total_rotation = 0
                    for i in range(1, len(recent_orientations)):
                        rot = recent_orientations[i] - recent_orientations[i-1]
                        # Normalize rotation
                        while rot > np.pi:
                            rot -= 2 * np.pi
                        while rot < -np.pi:
                            rot += 2 * np.pi
                        total_rotation += abs(rot)
                    
                    # If rotating excessively (>360 degrees) without progress, add moderate penalty
                    if total_rotation > np.pi * 2.0 and progress < 0.1:
                        progress_score -= 1.5
        
        # Combined score - progress is now the dominant factor to prevent circling
        total_score = (self.alpha * heading_score + 
                      self.beta * dist_score + 
                      self.gamma * velocity_score +
                      self.delta * progress_score)
        
        return total_score
    
    def plan_local_path(self, vehicle: Vehicle, 
                       goal: Tuple[float, float],
                       global_path=None,
                       current_path_idx=0,
                       previous_orientations=None) -> Tuple[float, float]:
        """
        DWA局部路径规划主函数
        
        Args:
            vehicle: 当前车辆状态
            goal: 目标点 (x, y)
            global_path: 全局路径点列表
            current_path_idx: 当前应该追踪的路径点索引
            previous_orientations: 历史朝向（用于检测绕圈）
            
        Returns:
            最优控制量 (v, omega)
        """
        # 1. 计算动态窗口
        v_low, v_high, w_low, w_high = self.calculate_dynamic_window(vehicle)
        
        # 检查窗口有效性
        if v_low > v_high or w_low > w_high:
            return 0.0, 0.0
        
        # 2. 速度采样
        velocities = self.sample_velocities(v_low, v_high, w_low, w_high)
        
        # 3. 轨迹预测和评价
        best_score = -float('inf')
        best_v = 0.0
        best_omega = 0.0
        
        for v, omega in velocities:
            # 预测轨迹
            trajectory = self.predict_trajectory(vehicle, v, omega)
            
            # 评价轨迹 - 使用全局路径引导和绕圈检测
            score = self.evaluate_trajectory(trajectory, goal, v, 
                                           global_path, current_path_idx,
                                           previous_orientations)
            
            if score > best_score:
                best_score = score
                best_v = v
                best_omega = omega
        
        return best_v, best_omega
