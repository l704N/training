# 自动巡逻节点运行说明（选做）
【小车自动寻路】 https://www.bilibili.com/video/BV1GKCTzeE9G/?share_source=copy_web&vd_source=e5d94227e16a7562a897f1d5b06c837e

本节点使用 原生 `rclpy` ActionClient 顺序执行
`navigate_to_pose` 目标。只有 Action 返回 `STATUS_SUCCEEDED` 时，程序才把该点记为
“到达”；目标发送成功、目标被接受、收到 Feedback 都不算到达。

源码、参数、点位配置和 launch 文件全部收在 `patrol_node/` 包内

```text
04-nav2/patrol_node/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/patrol_node
├── config/
│   ├── patrol_node.yaml
│   ├── patrol_points.yaml
│   └── patrol_points_failure.yaml
├── launch/
│   └── patrol.launch.py
└── patrol_node/
    ├── __init__.py
    └── patrol_node.py
```

## 依赖

- Ubuntu 22.04 + ROS 2 Humble
- `nav2_bringup`、`nav2_msgs`、`turtlebot3_gazebo`
- `ament_index_python`、`launch`、`launch_ros`
- Python 3、`rclpy`、`PyYAML`

```bash
source /opt/ros/humble/setup.bash
ros2 pkg prefix nav2_bringup
```

## 构建命令

在 `04-nav2/` 目录构建。`patrol_node` 是一个 `ament_python` 包，`config/` 和
`launch/` 会被安装到 `share/patrol_node/` 下。

```bash
source /opt/ros/humble/setup.bash
cd ~/venom_cpp_basics/training/04-nav2

colcon build --packages-select patrol_node --symlink-install
source install/setup.bash
```

建议保留 `--symlink-install`：这样修改包内的 `config/*.yaml` 后，重启节点即可生效，
不需要重新编译源码。

## 启动命令

### 1. 终端 A：启动 Gazebo、RViz、Nav2

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/opt/ros/humble/share/turtlebot3_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}
export GAZEBO_MODEL_DATABASE_URI=""

ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```

等 RViz 和 Gazebo 正常显示后，先用 RViz 的 **2D Pose Estimate** 给机器人一个
初始位姿。AMCL 未初始化时，第一个点就可能直接失败。

### 2. 终端 B：启动巡逻节点

```bash
source /opt/ros/humble/setup.bash
cd ~/venom_cpp_basics/training/04-nav2
source install/setup.bash

ros2 launch patrol_node patrol.launch.py
```

launch 文件会自动读取包内的：

- `share/patrol_node/config/patrol_node.yaml`
- `share/patrol_node/config/patrol_points.yaml`

也可以不经过 launch，直接用 `ros2 run`：

```bash
ros2 run patrol_node patrol_node \
  --ros-args \
  --params-file "$(ros2 pkg prefix --share patrol_node)/config/patrol_node.yaml"
```

`patrol_node.yaml` 中 `points_file` 留空时，节点会自动读取包安装目录下的
`share/patrol_node/config/patrol_points.yaml`，因此不再依赖启动时的当前目录。

## 点位配置与使用方法

正常巡逻点位在：

```text
04-nav2/patrol_node/config/patrol_points.yaml
```

```yaml
frame_id: map
points:
  - name: A
    x: -2.00
    y: 0.00
    yaw: 0.00
  - name: B
    x: 0.00
    y: 2.00
    yaw: 1.57
  - name: C
    x: 0.00
    y: -2.00
    yaw: -1.57
```

- 执行顺序就是 `points` 列表从上到下的顺序。
- 修改顺序：直接交换列表中的点位块，然后重启节点。
- 增加 D 点：在列表任意位置追加一个完整点位块，例如：

  ```yaml
  - name: D
    x: 2.00
    y: 0.00
    yaw: 3.14
  ```

- 使用 `--symlink-install` 构建时，修改源文件后只需重启节点，不用改源码、不用重新编译。
- `x`、`y` 单位为米，`yaw` 单位为弧度。
- 不知道地图坐标时，在终端运行 `ros2 topic echo /clicked_point`，再用 RViz 的
  **Publish Point** 点击地图取点。
- 当前示例点位已按默认 `turtlebot3_world` 地图选取，并已用 Nav2 的
  `compute_path_to_pose` 验证可规划。不要直接把点放在地图外墙外，除非是在做失败场景。
- 地图 YAML 的 `origin` 是左下角，而 PGM 图像第一行对应地图上方；手工算坐标时
  注意不要弄反 y 方向。最稳妥的方法仍是 RViz 的 **Publish Point** 取点。

### 使用其他点位文件

可以通过 launch 参数覆盖点位文件，不需要改 `patrol_node.yaml`：

```bash
ros2 launch patrol_node patrol.launch.py \
  points_file:="$(ros2 pkg prefix --share patrol_node)/config/patrol_points_failure.yaml"
```

也可以直接传绝对路径，或使用 `ros2 run` 的 `-p points_file:=...` 覆盖。

常用节点参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `points_file` | 空（使用包内 `config/patrol_points.yaml`） | 点位文件路径 |
| `goal_timeout_sec` | `120.0` | 单点最长执行时间，超时主动 cancel |
| `max_retries` | `1` | 首次失败后最多重试次数；总尝试次数 = 1 + `max_retries` |
| `retry_interval_sec` | `2.0` | 重试间隔，用一次性 timer 实现，不在回调里 sleep |
| `on_failure` | `skip` | `skip` 跳过继续；`stop` 立即结束 |

## 失败处理策略

1. 每个点发送后等待 Action 的最终 Result。
2. `STATUS_SUCCEEDED` 才打印“成功（已到达）”并计入成功数。
3. `STATUS_ABORTED`、目标被拒绝、结果异常都打印“失败”，进入有限重试。
4. `STATUS_CANCELED` 打印“取消”。如果是本节点看门狗超时后主动取消，则标注
   “超时 watchdog 主动取消”，之后同样按失败处理。
5. 每个点最多尝试 `1 + max_retries` 次。达到上限后：
   - `on_failure=skip`：记录失败点，继续下一点；
   - `on_failure=stop`：停止巡逻。
6. 最后打印逐点汇总。只要有失败点，就输出类似：

   ```text
   巡逻结束：成功 2/3，失败点：X_WALL，巡逻未全部成功
   ```
   不会把失败点算作到达。

## 三个验收场景

### 场景 1：正常巡逻

```bash
ros2 launch patrol_node patrol.launch.py
```

观察终端依次出现 A、B、C 的：

```text
[点名] 第 1 次目标：成功（已到达）
```

三段都成功后，最后应打印：

```text
巡逻结束：成功 3/3，全部巡逻成功
```

### 场景 2：修改点位

不需要改 `patrol_node.py`：

1. 编辑 `04-nav2/patrol_node/config/patrol_points.yaml`，交换点位顺序，或在列表中追加 D；
2. 重新执行同一个 `ros2 launch` 命令；
3. 终端启动日志中的 `已加载 ... 个巡逻点：...` 会显示新顺序；
4. 机器人按新配置执行。

### 场景 3：失败处理

包内已经提供 `config/patrol_points_failure.yaml`，其中 `X_WALL(4.50, 0.00)` 位于
默认地图封闭外墙外侧，离可通行区域超过 0.6 m：

```bash
ros2 launch patrol_node patrol.launch.py \
  points_file:="$(ros2 pkg prefix --share patrol_node)/config/patrol_points_failure.yaml"
```

预期过程：

1. A 到达；
2. `X_WALL` 的导航目标被 Nav2 拒绝规划，返回 `ABORTED`；
3. 节点按 `max_retries=1` 重试一次，再次失败；
4. `on_failure=skip`，跳过 `X_WALL`，继续去 C；
5. C 到达；
6. 最终汇总为 `成功 2/3，失败点：X_WALL，巡逻未全部成功`。

演示“失败后立即停止”，增加 launch 参数：

```bash
ros2 launch patrol_node patrol.launch.py \
  points_file:="$(ros2 pkg prefix --share patrol_node)/config/patrol_points_failure.yaml" \
  on_failure:=stop
```

此时 X_WALL 最终失败后不再前往 C，汇总中 C 会显示“未执行”。

## 目录与提交说明

包内自包含结构：

```text
04-nav2/patrol_node/
├── README.md
├── package.xml
├── setup.py
├── setup.cfg
├── resource/patrol_node
├── config/
│   ├── patrol_node.yaml              # 节点参数
│   ├── patrol_points.yaml            # 正常巡逻点位
│   └── patrol_points_failure.yaml    # 失败场景点位
├── launch/
│   └── patrol.launch.py              # 包内配置的一键启动
└── patrol_node/
    ├── __init__.py
    └── patrol_node.py
```

