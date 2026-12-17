"""
Simulation Experiment Scenes Module: Create different test environments
Corresponds to Section 3 of the paper: Experimental Setup
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import numpy as np
from typing import List, Tuple
from environment import GridMap, StaticObstacle, DynamicObstacle


def create_empty_scene() -> GridMap:
    """创建无障碍物场景（论文图6）"""
    grid_map = GridMap(width=20, height=20, resolution=1.0)
    return grid_map


def create_single_static_obstacle_scene() -> Tuple[GridMap, List[StaticObstacle]]:
    """创建单个静态障碍物场景（论文图7）"""
    grid_map = GridMap(width=20, height=20, resolution=1.0)
    
    # 在路径中间放置一个静态障碍物
    obstacles = [StaticObstacle(10, 10)]
    
    for obs in obstacles:
        grid_map.set_obstacle(obs.x, obs.y, obs.obstacle_type)
    
    return grid_map, obstacles


def create_multiple_static_obstacles_scene(num_obstacles: int = 4) -> Tuple[GridMap, List[StaticObstacle]]:
    """
    创建多个静态障碍物场景（根据论文实际图像设计）
    障碍物为不规则矩形块，散布在地图中
    起点(1,2)，终点(19,20)
    
    Args:
        num_obstacles: 障碍物块数量（每个块包含多个网格）
        
    Returns:
        网格地图和障碍物列表
    """
    grid_map = GridMap(width=20, height=20, resolution=1.0)
    
    # 根据论文图像，设计不规则矩形障碍物
    # 每个障碍物是一个矩形块，占据多个网格
    # 格式: (x_start, y_start, width, height)
    obstacle_configs = [
        # 底部区域
        (3, 4, 2, 2),     # 障碍1: 2x2方块(左下)
        (7, 4, 2, 2),     # 障碍2: 2x2方块(底部中间)
        (14, 4, 3, 3),    # 障碍3: 3x3大方块(右下)
        
        # 下部中间区域
        (5, 7, 2, 1),     # 障碍4: 2x1横条
        (9, 8, 2, 1),     # 障碍5: 2x1横条
        (18, 7, 1, 3),    # 障碍6: 1x3竖条(右边缘)
        
        # 中部区域
        (3, 13, 2, 3),    # 障碍7: 2x3竖条(左侧)
        (7, 13, 2, 3),    # 障碍8: 2x3竖条(左中)
        (10, 12, 3, 2),   # 障碍9: 3x2横块(中心)
        (15, 13, 2, 2),   # 障碍10: 2x2方块(右中)
        
        # 顶部区域
        (3, 19, 4, 2),    # 障碍11: 4x2横条(左上)
        (9, 17, 3, 2),    # 障碍12: 3x2横块(上中)
        (15, 17, 2, 2),   # 障碍13: 2x2方块(右上)
    ]
    
    # 根据需要的障碍物块数量选择配置
    if num_obstacles == 4:
        # 论文实验3：选择4个较大的障碍物块，迫使路径绕行
        selected_configs = [
            obstacle_configs[2],   # (14,4,3,3) - 3x3大方块
            obstacle_configs[6],   # (3,13,2,3) - 2x3竖条
            obstacle_configs[8],   # (10,12,3,2) - 3x2中心块
            obstacle_configs[10],  # (3,19,4,2) - 4x2顶部横条
        ]
    elif num_obstacles == 1:
        # 论文实验2：单个障碍物
        selected_configs = [obstacle_configs[6]]  # (3,13,2,3) - 2x3竖条
    else:
        # 通用情况：使用前N个配置
        selected_configs = obstacle_configs[:min(num_obstacles, len(obstacle_configs))]
    
    obstacles = []
    for x_start, y_start, width, height in selected_configs:
        # 为每个矩形块创建多个网格障碍
        for dx in range(width):
            for dy in range(height):
                x = x_start + dx
                y = y_start + dy
                # 确保在边界内
                if 0 <= x < 20 and 0 <= y < 20:
                    obs = StaticObstacle(x, y)
                    obstacles.append(obs)
                    grid_map.set_obstacle(x, y, obs.obstacle_type)
    
    return grid_map, obstacles


def create_random_obstacles_scene(num_obstacles: int = 3) -> Tuple[GridMap, List[StaticObstacle]]:
    """
    创建随机障碍物场景（论文图9）
    障碍物放置在对角线路径附近
    
    Args:
        num_obstacles: 随机障碍物数量
        
    Returns:
        网格地图和障碍物列表
    """
    grid_map = GridMap(width=20, height=20, resolution=1.0)
    
    obstacles = []
    np.random.seed(42)  # 固定随机种子以便复现
    
    # 在(1,1)到(18,18)对角线附近生成障碍物
    for _ in range(num_obstacles):
        while True:
            # 在对角线附近随机生成
            t = np.random.uniform(0.2, 0.8)  # 参数化位置
            base_x = int(1 + t * 17)
            base_y = int(1 + t * 17)
            
            # 添加随机偏移（±2格）
            x = max(2, min(17, base_x + np.random.randint(-2, 3)))
            y = max(2, min(17, base_y + np.random.randint(-2, 3)))
            
            # 避免重复位置
            if not grid_map.is_occupied(x, y):
                obs = StaticObstacle(x, y)
                obstacles.append(obs)
                grid_map.set_obstacle(obs.x, obs.y, obs.obstacle_type)
                break
    
    return grid_map, obstacles


def create_dynamic_obstacle_scene() -> Tuple[GridMap, List[DynamicObstacle]]:
    """
    创建动态障碍物场景（论文图10-13）
    动态障碍物横穿主路径，测试实时避障
    
    Returns:
        网格地图和动态障碍物列表
    """
    grid_map = GridMap(width=20, height=20, resolution=1.0)
    
    # 创建一个穿越对角线路径的动态障碍物
    # 从(18, 1)向(1, 18)移动，与主路径交叉
    dynamic_obstacles = [
        DynamicObstacle(x=15, y=5, vx=-0.3, vy=0.3)  # 斜向穿越路径
    ]
    
    for obs in dynamic_obstacles:
        grid_map.set_obstacle(obs.x, obs.y, obs.obstacle_type)
    
    return grid_map, dynamic_obstacles


def create_mixed_obstacles_scene(num_static: int = 4) -> Tuple[GridMap, List]:
    """
    创建混合障碍物场景（静态+动态）（论文图11-13）
    
    Args:
        num_static: 静态障碍物数量
        
    Returns:
        网格地图和所有障碍物列表
    """
    grid_map = GridMap(width=20, height=20, resolution=1.0)
    
    all_obstacles = []
    
    # 添加静态障碍物（不规则散布，类似图12-13）
    if num_static == 4:
        static_positions = [
            (6, 7),   # 第一个障碍
            (9, 8),   # 第二个障碍  
            (11, 13), # 第三个障碍
            (14, 12)  # 第四个障碍
        ]
    else:
        # 通用情况：沿对角线不规则散布
        static_positions = []
        spacing = 20 // (num_static + 1)
        for i in range(num_static):
            base_pos = spacing * (i + 1)
            offset_x = (i % 2) * 2 - 1
            offset_y = ((i + 1) % 2) * 2 - 1
            x = max(2, min(17, base_pos + offset_x))
            y = max(2, min(17, base_pos + offset_y))
            static_positions.append((x, y))
    
    for i in range(min(num_static, len(static_positions))):
        x, y = static_positions[i]
        obs = StaticObstacle(x, y)
        all_obstacles.append(obs)
        grid_map.set_obstacle(obs.x, obs.y, obs.obstacle_type)
    
    # 添加动态障碍物（穿越路径）
    dynamic_obs = DynamicObstacle(x=15, y=5, vx=-0.3, vy=0.3)
    all_obstacles.append(dynamic_obs)
    grid_map.set_obstacle(dynamic_obs.x, dynamic_obs.y, dynamic_obs.obstacle_type)
    
    return grid_map, all_obstacles


def update_dynamic_obstacles(grid_map: GridMap, 
                            dynamic_obstacles: List[DynamicObstacle]):
    """
    更新所有动态障碍物的位置
    
    Args:
        grid_map: 网格地图
        dynamic_obstacles: 动态障碍物列表
    """
    for obs in dynamic_obstacles:
        if isinstance(obs, DynamicObstacle):
            obs.update(grid_map)


class SceneManager:
    """Scene Manager: Unified management of different experiment scenes"""
    
    def __init__(self):
        self.scenes = {}
    
    def setup_experiment_1_no_obstacles(self):
        """Experiment 1: No obstacle scene"""
        grid_map = create_empty_scene()
        self.scenes['exp1_no_obstacles'] = {
            'grid_map': grid_map,
            'start_world': (1.0, 2.0),
            'goal_world': (19.0, 20.0),
            'description': 'No obstacle scene'
        }
    
    def setup_experiment_2_single_static(self):
        """Experiment 2: Single static obstacle"""
        grid_map, obstacles = create_single_static_obstacle_scene()
        self.scenes['exp2_single_static'] = {
            'grid_map': grid_map,
            'obstacles': obstacles,
            'start_world': (1.0, 2.0),
            'goal_world': (19.0, 20.0),
            'description': 'Single static obstacle scene'
        }
    
    def setup_experiment_3_multiple_static(self, num_obstacles: int = 4):
        """Experiment 3: Multiple static obstacles"""
        grid_map, obstacles = create_multiple_static_obstacles_scene(num_obstacles)
        self.scenes[f'exp3_{num_obstacles}_static'] = {
            'grid_map': grid_map,
            'obstacles': obstacles,
            'start_world': (1.0, 2.0),
            'goal_world': (19.0, 20.0),
            'description': f'{num_obstacles} static obstacles scene'
        }
    
    def setup_experiment_4_random_obstacles(self, num_obstacles: int = 3):
        """Experiment 4: Random obstacles"""
        grid_map, obstacles = create_random_obstacles_scene(num_obstacles)
        self.scenes[f'exp4_{num_obstacles}_random'] = {
            'grid_map': grid_map,
            'obstacles': obstacles,
            'start_world': (1.0, 2.0),
            'goal_world': (19.0, 20.0),
            'description': f'{num_obstacles} random obstacles scene'
        }
    
    def setup_experiment_5_dynamic_obstacle(self):
        """Experiment 5: Dynamic obstacle"""
        grid_map, obstacles = create_dynamic_obstacle_scene()
        self.scenes['exp5_dynamic'] = {
            'grid_map': grid_map,
            'obstacles': obstacles,
            'dynamic_obstacles': obstacles,
            'start_world': (1.0, 2.0),
            'goal_world': (19.0, 20.0),
            'description': 'Dynamic obstacle scene'
        }
    
    def setup_experiment_6_mixed_obstacles(self, num_static: int = 4):
        """Experiment 6: Mixed obstacles (static + dynamic)"""
        grid_map, obstacles = create_mixed_obstacles_scene(num_static)
        
        # Separate dynamic obstacles
        dynamic_obs = [obs for obs in obstacles if isinstance(obs, DynamicObstacle)]
        
        self.scenes[f'exp6_mixed_{num_static}_static'] = {
            'grid_map': grid_map,
            'obstacles': obstacles,
            'dynamic_obstacles': dynamic_obs,
            'start_world': (1.0, 2.0),
            'goal_world': (19.0, 20.0),
            'description': f'Mixed obstacles scene ({num_static} static + 1 dynamic)'
        }
    
    def get_scene(self, scene_name: str) -> dict:
        """获取指定场景"""
        if scene_name not in self.scenes:
            raise ValueError(f"场景 '{scene_name}' 不存在")
        return self.scenes[scene_name]
    
    def get_all_scenes(self) -> dict:
        """获取所有场景"""
        return self.scenes
