# CSRF_ws

#### 介绍
CSRF_ws 是一个用于仿真的 RViz 可视化工具，包含无人机飞控仿真包及其他 RViz 可视化功能包。

#### 软件架构
本项目基于以下技术栈：
- **Controller**：无人机飞控仿真包。
- **Dubins2d**：杜宾斯轨迹规划。
- **sensor_property**：传感器的仿真。
- **visualization**：包含无人机、栅格图、障碍物、概率地图的可视化包。

#### 安装教程

1. 克隆仓库到本地：
   ```bash
   git clone https://your-repo-url.git
   ```
2. 进入项目目录并编译：
   ```bash
   cd CSRF_ws
   catkin_make
   ```
3. 启动服务：
   ```bash
   roslaunch manager_cmd swarm.launch
   ```

#### 使用说明

。
1. 使用 `swarm.launch` 文件加载仿真环境，查看无人机飞控、轨迹规划及传感器仿真效果。
2. 根据需要修改配置文件以适配不同的仿真场景。


