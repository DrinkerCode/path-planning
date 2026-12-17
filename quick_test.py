"""
Quick Test Script: Verify basic functionality
"""

import sys

# Set UTF-8 encoding for Windows console
if sys.platform == 'win32':
    import io
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')

import numpy as np

def test_imports():
    """Test if all modules can be imported normally"""
    print("Test 1: Checking module imports...")
    try:
        from environment import GridMap, StaticObstacle, DynamicObstacle, Vehicle
        from improved_astar import improved_a_star, traditional_a_star
        from dwa_planner import DWAPlanner
        from hybrid_planner import HybridPlanner
        from simulation_scenes import SceneManager
        print("  [PASS] All modules imported successfully")
        return True
    except Exception as e:
        print(f"  [FAIL] Module import error: {e}")
        return False


def test_grid_map():
    """Test grid map functionality"""
    print("\nTest 2: Checking grid map...")
    try:
        from environment import GridMap
        
        grid_map = GridMap(width=20, height=20, resolution=1.0)
        
        # 测试边界检查
        assert grid_map.is_valid(5, 5) == True
        assert grid_map.is_valid(-1, 5) == False
        assert grid_map.is_valid(20, 5) == False
        
        # 测试障碍物设置
        grid_map.set_obstacle(10, 10, 1)
        assert grid_map.is_occupied(10, 10) == True
        assert grid_map.is_occupied(5, 5) == False
        
        # 测试坐标转换
        gx, gy = grid_map.world_to_grid(5.5, 10.5)
        assert gx == 5 and gy == 10
        
        print("  [PASS] Grid map functionality is normal")
        return True
    except Exception as e:
        print(f"  [FAIL] Grid map error: {e}")
        return False


def test_astar():
    """Test A* algorithm"""
    print("\nTest 3: Checking A* algorithm...")
    try:
        from environment import GridMap
        from improved_astar import improved_a_star, traditional_a_star
        
        grid_map = GridMap(width=10, height=10, resolution=1.0)
        
        # 添加一些障碍物
        for i in range(3, 7):
            grid_map.set_obstacle(i, 5, 1)
        
        start = (1, 1)
        goal = (8, 8)
        
        # 测试传统A*
        path_trad = traditional_a_star(grid_map, start, goal)
        assert path_trad is not None
        assert len(path_trad) > 0
        assert path_trad[0] == start
        assert path_trad[-1] == goal
        
        # 测试改进A*
        path_imp = improved_a_star(grid_map, start, goal)
        assert path_imp is not None
        assert len(path_imp) > 0
        assert path_imp[0] == start
        assert path_imp[-1] == goal
        
        # 改进A*的路径应该更短或相等
        assert len(path_imp) <= len(path_trad)
        
        print(f"  [PASS] A* algorithm is normal")
        print(f"    Traditional A* path points: {len(path_trad)}")
        print(f"    Improved A* path points: {len(path_imp)}")
        return True
    except Exception as e:
        print(f"  [FAIL] A* algorithm error: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_dwa():
    """Test DWA algorithm"""
    print("\nTest 4: Checking DWA algorithm...")
    try:
        from environment import GridMap, Vehicle
        from dwa_planner import DWAPlanner
        
        grid_map = GridMap(width=10, height=10, resolution=1.0)
        vehicle = Vehicle(x=2.0, y=2.0, theta=0.0)
        
        planner = DWAPlanner(grid_map)
        
        # 测试动态窗口计算
        v_low, v_high, w_low, w_high = planner.calculate_dynamic_window(vehicle)
        assert v_low >= 0
        assert v_high <= 2.0
        
        # 测试速度采样
        velocities = planner.sample_velocities(v_low, v_high, w_low, w_high)
        assert len(velocities) > 0
        
        # 测试轨迹预测
        trajectory = planner.predict_trajectory(vehicle, 1.0, 0.1)
        assert len(trajectory) > 0
        
        # 测试局部规划
        goal = (8.0, 8.0)
        v, omega = planner.plan_local_path(vehicle, goal)
        assert v >= 0
        
        print("  [PASS] DWA algorithm is normal")
        print(f"    Velocity samples: {len(velocities)}")
        print(f"    Optimal control: v={v:.2f}, omega={omega:.2f}")
        return True
    except Exception as e:
        print(f"  [FAIL] DWA algorithm error: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_hybrid_planner():
    """Test hybrid algorithm"""
    print("\nTest 5: Checking hybrid algorithm...")
    try:
        from environment import GridMap
        from hybrid_planner import HybridPlanner
        
        grid_map = GridMap(width=10, height=10, resolution=1.0)
        
        # 添加障碍物
        for i in range(3, 6):
            grid_map.set_obstacle(i, 5, 1)
        
        planner = HybridPlanner(grid_map, use_improved_astar=True)
        
        start_world = (1.0, 1.0)
        goal_world = (8.0, 8.0)
        
        result = planner.execute_hybrid_planning(start_world, goal_world, max_time=50.0)
        
        assert result['success'] == True
        assert len(result['trajectory']) > 0
        assert len(result['global_path']) > 0
        
        print("  [PASS] Hybrid algorithm is normal")
        print(f"    Trajectory points: {len(result['trajectory'])}")
        print(f"    Global path points: {len(result['global_path'])}")
        print(f"    Running time: {result['total_time']:.2f}s")
        print(f"    Path length: {result.get('path_length', 0):.2f}m")
        return True
    except Exception as e:
        print(f"  [FAIL] Hybrid algorithm error: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_scene_manager():
    """Test scene manager"""
    print("\nTest 6: Checking scene manager...")
    try:
        from simulation_scenes import SceneManager
        
        manager = SceneManager()
        manager.setup_experiment_1_no_obstacles()
        manager.setup_experiment_2_single_static()
        manager.setup_experiment_3_multiple_static(num_obstacles=4)
        
        scenes = manager.get_all_scenes()
        assert len(scenes) == 3
        
        print("  [PASS] Scene manager is normal")
        print(f"    Scenes created: {len(scenes)}")
        return True
    except Exception as e:
        print(f"  [FAIL] Scene manager error: {e}")
        import traceback
        traceback.print_exc()
        return False


def main():
    """Run all tests"""
    print("="*70)
    print("Quick Functionality Test")
    print("="*70)
    
    tests = [
        test_imports,
        test_grid_map,
        test_astar,
        test_dwa,
        test_hybrid_planner,
        test_scene_manager
    ]
    
    results = []
    for test in tests:
        try:
            result = test()
            results.append(result)
        except Exception as e:
            print(f"\n  [EXCEPTION] Exception occurred during test: {e}")
            import traceback
            traceback.print_exc()
            results.append(False)
    
    print("\n" + "="*70)
    print("Test Results Summary")
    print("="*70)
    
    passed = sum(results)
    total = len(results)
    
    print(f"Passed: {passed}/{total}")
    
    if passed == total:
        print("\nAll tests passed! The system can run normally.")
        return 0
    else:
        print(f"\n{total - passed} test(s) failed. Please check the error messages.")
        return 1


if __name__ == "__main__":
    exit_code = main()
    sys.exit(exit_code)
