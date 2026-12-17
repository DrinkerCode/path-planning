"""
Environment Setup Module: Define basic data structures such as grid maps, obstacles, etc.
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import numpy as np
from typing import List, Tuple, Optional


class GridMap:
    """网格地图类"""
    
    def __init__(self, width: int = 20, height: int = 20, resolution: float = 1.0):
        """
        初始化网格地图
        
        Args:
            width: 地图宽度（米）
            height: 地图高度（米）
            resolution: 网格分辨率（米/格）
        """
        self.width = width
        self.height = height
        self.resolution = resolution
        self.grid_width = int(width / resolution)
        self.grid_height = int(height / resolution)
        
        # 0: 空闲, 1: 静态障碍, 2: 动态障碍
        self.grid = np.zeros((self.grid_height, self.grid_width), dtype=int)
        
    def is_valid(self, x: int, y: int) -> bool:
        """检查坐标是否在地图范围内"""
        return 0 <= x < self.grid_width and 0 <= y < self.grid_height
    
    def is_occupied(self, x: int, y: int) -> bool:
        """检查指定位置是否被占用"""
        if not self.is_valid(x, y):
            return True
        return self.grid[y][x] > 0
    
    def set_obstacle(self, x: int, y: int, obstacle_type: int = 1):
        """设置障碍物"""
        if self.is_valid(x, y):
            self.grid[y][x] = obstacle_type
    
    def clear_obstacle(self, x: int, y: int):
        """清除障碍物"""
        if self.is_valid(x, y):
            self.grid[y][x] = 0
    
    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        """世界坐标转网格坐标"""
        gx = int(wx / self.resolution)
        gy = int(wy / self.resolution)
        return gx, gy
    
    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        """网格坐标转世界坐标（返回网格中心）"""
        wx = (gx + 0.5) * self.resolution
        wy = (gy + 0.5) * self.resolution
        return wx, wy


class Obstacle:
    """障碍物基类"""
    
    def __init__(self, x: int, y: int, obstacle_type: int = 1):
        """
        初始化障碍物
        
        Args:
            x: 网格x坐标
            y: 网格y坐标
            obstacle_type: 障碍物类型（1: 静态, 2: 动态）
        """
        self.x = x
        self.y = y
        self.obstacle_type = obstacle_type
    
    def update(self, grid_map: GridMap):
        """更新障碍物状态（动态障碍物需要重写）"""
        pass


class StaticObstacle(Obstacle):
    """静态障碍物"""
    
    def __init__(self, x: int, y: int):
        super().__init__(x, y, obstacle_type=1)


class DynamicObstacle(Obstacle):
    """动态障碍物"""
    
    def __init__(self, x: int, y: int, vx: float = 0.0, vy: float = 0.0):
        """
        初始化动态障碍物
        
        Args:
            x: 初始网格x坐标
            y: 初始网格y坐标
            vx: x方向速度（格/秒）
            vy: y方向速度（格/秒）
        """
        super().__init__(x, y, obstacle_type=2)
        self.vx = vx
        self.vy = vy
        self.prev_x = x
        self.prev_y = y
    
    def update(self, grid_map: GridMap):
        """更新动态障碍物位置"""
        # 清除旧位置
        grid_map.clear_obstacle(self.prev_x, self.prev_y)
        
        # 计算新位置
        new_x = self.x + self.vx
        new_y = self.y + self.vy
        
        # 边界检测和反弹
        if not grid_map.is_valid(int(new_x), int(new_y)):
            # 简单反弹策略
            if new_x < 0 or new_x >= grid_map.grid_width:
                self.vx = -self.vx
            if new_y < 0 or new_y >= grid_map.grid_height:
                self.vy = -self.vy
            new_x = self.x + self.vx
            new_y = self.y + self.vy
        
        # 更新位置
        self.prev_x = self.x
        self.prev_y = self.y
        self.x = int(new_x)
        self.y = int(new_y)
        
        # 设置新位置
        grid_map.set_obstacle(self.x, self.y, self.obstacle_type)


class Vehicle:
    """车辆模型"""
    
    def __init__(self, x: float, y: float, theta: float = 0.0, 
                 wheel_base: float = 0.5):
        """
        初始化车辆
        
        Args:
            x: 世界坐标x
            y: 世界坐标y
            theta: 朝向角（弧度）
            wheel_base: 轮距（米）
        """
        self.x = x
        self.y = y
        self.theta = theta
        self.wheel_base = wheel_base
        self.v = 0.0  # 线速度
        self.omega = 0.0  # 角速度
    
    def update_state(self, v: float, omega: float, dt: float):
        """
        更新车辆状态
        
        Args:
            v: 线速度（m/s）
            omega: 角速度（rad/s）
            dt: 时间步长（s）
        """
        self.x = self.x + v * np.cos(self.theta) * dt
        self.y = self.y + v * np.sin(self.theta) * dt
        self.theta = self.theta + omega * dt
        self.v = v
        self.omega = omega
    
    def get_state(self) -> Tuple[float, float, float]:
        """获取车辆状态"""
        return self.x, self.y, self.theta
