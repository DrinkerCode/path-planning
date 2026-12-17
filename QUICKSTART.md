# 快速开始指南

## 环境要求

- Python 3.8 或更高版本
- Windows 操作系统（本项目针对Windows优化）

## 安装步骤

### 方法1：使用批处理脚本（推荐）

1. 双击运行 `setup_env.bat`
2. 等待虚拟环境创建和依赖安装完成
3. 双击运行 `run_experiment.bat` 开始实验

### 方法2：使用PowerShell脚本

1. 右键点击 `setup_env.ps1`，选择"使用PowerShell运行"
2. 如果遇到执行策略错误，先运行：
   ```powershell
   Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
   ```
3. 然后再次运行 `setup_env.ps1`

### 方法3：手动安装

```powershell
# 1. 创建虚拟环境
python -m venv PathVenv

# 2. 激活虚拟环境
.\PathVenv\Scripts\Activate.ps1

# 3. 安装依赖
pip install -r requirements.txt
```

## 运行测试

在运行完整实验之前，建议先运行快速测试验证系统：

```powershell
# 激活虚拟环境
.\PathVenv\Scripts\Activate.ps1

# 运行测试
python quick_test.py
```

如果所有测试通过，系统将显示"所有测试通过！系统可以正常运行。"

## 运行实验

```powershell
# 激活虚拟环境
.\PathVenv\Scripts\Activate.ps1

# 运行完整实验
python main_experiment.py
```

实验将自动运行6个场景，并在 `results/` 目录生成：
- 各场景的路径规划对比图（PNG格式）
- 性能对比柱状图
- 实验总结报告（TXT格式）

## 查看结果

实验完成后，打开 `results/` 目录查看：

1. **场景对比图**：`exp*_comparison.png`
   - 展示传统A*+DWA与改进A*+DWA的路径对比
   
2. **动态障碍物图**：`exp5_dynamic_*.png`
   - 展示动态避障效果
   
3. **性能对比图**：`overall_performance_comparison.png`
   - 总体性能统计柱状图
   
4. **实验报告**：`experiment_summary.txt`
   - 文本格式的性能统计数据

## 常见问题

### Q1: 提示"找不到python命令"

**解决方案**：确保Python已正确安装并添加到系统PATH环境变量。

### Q2: PowerShell无法运行脚本

**解决方案**：以管理员身份运行PowerShell，然后执行：
```powershell
Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
```

### Q3: matplotlib中文显示为方框

**解决方案**：这是字体问题，不影响功能。如需显示中文，可修改代码中的字体设置。

### Q4: 虚拟环境激活失败

**解决方案**：
- 批处理用户：使用 `setup_env.bat` 和 `run_experiment.bat`
- PowerShell用户：确保执行策略允许脚本运行

### Q5: 依赖包安装失败

**解决方案**：
```powershell
# 升级pip
python -m pip install --upgrade pip

# 重新安装
pip install -r requirements.txt
```

## 自定义实验

要创建自己的实验场景，参考以下示例：

```python
from environment import GridMap
from hybrid_planner import HybridPlanner
from visualization import visualize_single_experiment

# 创建自定义地图
grid_map = GridMap(width=20, height=20, resolution=1.0)

# 添加障碍物
for i in range(5, 15):
    grid_map.set_obstacle(i, 10, obstacle_type=1)

# 创建规划器
planner = HybridPlanner(grid_map, use_improved_astar=True)

# 执行规划
start = (1.0, 1.0)
goal = (18.0, 18.0)
result = planner.execute_hybrid_planning(start, goal)

# 可视化
if result['success']:
    visualize_single_experiment(
        grid_map,
        result['global_path'],
        result['trajectory'],
        start,
        goal,
        algorithm_name="Custom Test",
        save_path="custom_result.png"
    )
```

## 性能调优

如果实验运行较慢，可以调整以下参数：

### 在 `dwa_planner.py` 中：

```python
# 减少预测时间（默认2.0秒）
self.predict_time = 1.5

# 增大速度采样分辨率（减少采样数）
self.v_resolution = 0.2    # 原值0.1
self.w_resolution = 0.1    # 原值0.05
```

### 在 `main_experiment.py` 中：

```python
# 减少最大运行时间
result = planner.execute_hybrid_planning(start, goal, max_time=50.0)

# 增大控制周期dt
result = planner.execute_hybrid_planning(start, goal, dt=0.2)
```

## 下一步

- 阅读 `README.md` 了解详细的算法原理和参数说明
- 查看各个模块的源代码和注释
- 尝试修改场景配置，观察不同效果
- 根据实际需求调整算法参数

## 技术支持

如遇到问题：
1. 首先运行 `quick_test.py` 检查基本功能
2. 查看控制台输出的错误信息
3. 确认虚拟环境已正确激活
4. 检查所有依赖包是否已安装

祝使用愉快！
