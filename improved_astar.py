"""
Improved A* Algorithm Module: Includes traditional A* and improved A* (key node extraction optimization)
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import heapq
import numpy as np
from typing import List, Tuple, Optional
from environment import GridMap


class Node:
    """A*算法节点"""
    
    def __init__(self, x: int, y: int, g: float = 0, h: float = 0, parent=None):
        self.x = x
        self.y = y
        self.g = g  # 从起点到当前节点的实际代价
        self.h = h  # 从当前节点到终点的启发式估计
        self.parent = parent
    
    @property
    def f(self) -> float:
        """总评估函数 f = g + h"""
        return self.g + self.h
    
    def __lt__(self, other):
        return self.f < other.f
    
    def __eq__(self, other):
        return self.x == other.x and self.y == other.y
    
    def __hash__(self):
        return hash((self.x, self.y))


def euclidean_distance(x1: int, y1: int, x2: int, y2: int) -> float:
    """计算欧几里得距离"""
    return np.sqrt((x1 - x2)**2 + (y1 - y2)**2)


def line_of_sight_check(grid_map: GridMap, x1: int, y1: int, 
                        x2: int, y2: int) -> bool:
    """
    视线检查：判断两点之间的连线是否穿过障碍物
    使用Bresenham直线算法
    
    Args:
        grid_map: 网格地图
        x1, y1: 起点坐标
        x2, y2: 终点坐标
        
    Returns:
        True: 连线不穿过障碍物（可见）
        False: 连线穿过障碍物（不可见）
    """
    dx = abs(x2 - x1)
    dy = abs(y2 - y1)
    sx = 1 if x1 < x2 else -1
    sy = 1 if y1 < y2 else -1
    err = dx - dy
    
    curr_x, curr_y = x1, y1
    
    while True:
        # 检查当前点是否为障碍物
        if grid_map.is_occupied(curr_x, curr_y):
            return False
        
        # 到达终点
        if curr_x == x2 and curr_y == y2:
            break
        
        # Bresenham算法步进
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            curr_x += sx
        if e2 < dx:
            err += dx
            curr_y += sy
    
    return True


def traditional_a_star(grid_map: GridMap, start: Tuple[int, int], 
                       goal: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
    """
    传统A*算法
    
    Args:
        grid_map: 网格地图
        start: 起点坐标 (x, y)
        goal: 终点坐标 (x, y)
        
    Returns:
        路径列表 [(x1,y1), (x2,y2), ...] 或 None（无路径）
    """
    start_node = Node(start[0], start[1])
    goal_node = Node(goal[0], goal[1])
    
    open_list = []
    closed_set = set()
    
    heapq.heappush(open_list, start_node)
    
    # 8方向移动
    directions = [(-1, -1), (-1, 0), (-1, 1),
                  (0, -1),          (0, 1),
                  (1, -1),  (1, 0),  (1, 1)]
    
    while open_list:
        current = heapq.heappop(open_list)
        
        # 到达目标
        if current == goal_node:
            path = []
            while current:
                path.append((current.x, current.y))
                current = current.parent
            return path[::-1]
        
        closed_set.add((current.x, current.y))
        
        for dx, dy in directions:
            neighbor_x = current.x + dx
            neighbor_y = current.y + dy
            
            # 检查边界和障碍物
            if not grid_map.is_valid(neighbor_x, neighbor_y):
                continue
            if grid_map.is_occupied(neighbor_x, neighbor_y):
                continue
            if (neighbor_x, neighbor_y) in closed_set:
                continue
            
            # 计算代价
            move_cost = np.sqrt(dx**2 + dy**2)
            g = current.g + move_cost
            h = euclidean_distance(neighbor_x, neighbor_y, goal[0], goal[1])
            
            neighbor_node = Node(neighbor_x, neighbor_y, g, h, current)
            heapq.heappush(open_list, neighbor_node)
    
    return None  # 无路径


def extract_key_nodes(grid_map: GridMap, 
                      path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    """
    关键节点提取：去除冗余转弯点
    
    算法步骤：
    1. 从起点开始，尝试跳过中间节点
    2. 使用视线检查判断是否可以直连
    3. 如果视线被阻挡，则保留前一个节点作为关键节点
    
    Args:
        grid_map: 网格地图
        path: 原始路径
        
    Returns:
        优化后的路径
    """
    if len(path) <= 2:
        return path
    
    optimized_path = [path[0]]  # 添加起点
    i = 0
    
    while i < len(path) - 1:
        # 从当前位置尝试跳到最远的可见节点
        j = len(path) - 1
        while j > i + 1:
            if line_of_sight_check(grid_map, path[i][0], path[i][1],
                                   path[j][0], path[j][1]):
                # 可见，可以直连
                break
            j -= 1
        
        # 添加关键节点
        if j == i + 1:
            # 下一个节点就是关键节点
            optimized_path.append(path[i + 1])
            i += 1
        else:
            # 跳到最远的可见节点
            optimized_path.append(path[j])
            i = j
    
    return optimized_path


def improved_a_star(grid_map: GridMap, start: Tuple[int, int], 
                    goal: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
    """
    改进的A*算法：传统A* + 关键节点提取
    
    Args:
        grid_map: 网格地图
        start: 起点坐标 (x, y)
        goal: 终点坐标 (x, y)
        
    Returns:
        优化后的路径列表
    """
    # 第一步：使用传统A*找到初始路径
    raw_path = traditional_a_star(grid_map, start, goal)
    
    if raw_path is None:
        return None
    
    # 第二步：提取关键节点，去除冗余转弯点
    optimized_path = extract_key_nodes(grid_map, raw_path)
    
    return optimized_path
