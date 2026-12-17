# Path-Planning 路径规划

> 改进 A* 全局规划 + DWA 局部避障的 Python 实现

## 简介
路径规划算法实现：改进 A* 全局路径规划与 DWA 局部动态窗口避障，含环境建模与可视化。

## 功能与内容
- 改进 A* 全局路径规划
- DWA 局部避障
- 栅格地图与路径可视化

## 技术栈
Python、NumPy、Matplotlib

## 目录结构
```text
path-planning/
├── results/
├── .gitignore
├── dwa_planner.py
├── environment.py
├── hybrid_planner.py
├── improved_astar.py
├── main_experiment.py
├── quick_test.py
├── QUICKSTART.md
├── README.md
├── requirements.txt
├── run_experiment.bat
├── setup_env.bat
├── setup_env.ps1
├── simulation_scenes.py
├── visualization.py
```

## 运行说明
pip install -r requirements.txt 后运行主脚本

## 备注
已剔除虚拟环境、依赖二进制与缓存文件。
本仓库由本地项目整理后上传：已剔除 node_modules、虚拟环境、构建产物、模型权重、数据库等大文件，敏感配置（.env、API Key、口令）已移除或脱敏。
