# AirHUST 2026 · 第五关（综合任务）

起飞悬停 → 避障 → 穿门 → 视觉识别 → 降落

---

## 前置条件

| 依赖 | 说明 |
|---|---|
| ROS Noetic | — |
| PX4-Autopilot | 默认 `$HOME/PX4-Autopilot` |
| 课程工作空间 | 提供 `simulation`、`livox_ros_driver2`、`livox_laser_simulation` |
| ultralytics + torch | 视觉推理：`pip3 install ultralytics` |

## 编译

```zsh
cd final_ws
chmod +x install.sh && ./install.sh
catkin_make
```

## 初始化（每个新终端都要执行）

```zsh
cd final_ws
source champ.sh
```

`champ.sh` 会自动加载 ROS、外部工作空间、PX4 和 Gazebo 插件路径，并自检 6 个包。
外部工作空间不在常见位置时：`EXTERNAL_WS=/你的路径 source champ.sh`

## 运行（4 个终端，每个都先 `source champ.sh`）

```zsh
# A 仿真
roslaunch airhust_complete_mission mission.launch

# B 视觉服务
roslaunch mission_vision vision.launch

# C 主控（起飞 → 避障 → 穿门 → 视觉 → 降落）
roslaunch airhust_complete_mission dwa.launch

# D 确认雷达有数据
rostopic hz /livox/lidar
```

> `/livox/lidar` 必须有频率（约 10 Hz），否则避障和穿门无法工作。

---

## 实现说明

```text
主控 `dwa_node`（队友）：起飞、A* 全局规划避障、两道门对准与穿越
感知 `mission_perception`（队友）：从点云检测门洞与障碍，输出 gate_fixed / gate_random
视觉 `mission_vision`（本人）：二维码解码、pad 检测、像素→世界坐标，输出两个服务
```

主控在 `phase 11` 到达视觉区后交给视觉段：`phase 12~19` 依次完成
飞到二维码上方 → 调用 `/vision/decode_qr` → 依次飞到三个候选 pad 并调用
`/vision/find_pad` 确认 → 边降边修正水平位置 → `AUTO.LAND`。

### 关键技术点

**1. 点云来源去重**
`dwa_node` 里原本有两个回调都在写同一个 `bins[]` 数组（`lidar_cb` 订阅
`/livox/lidar`，`cloud_cb` 订阅 `/perception/debug/cloud`），两者每次都会先清零，
互相覆盖，导致 `near=` 在最前和最后之间乱跳、避障判断不稳定。
现在只保留 `lidar_cb`（原始雷达，机体系，不依赖建图链路），`cloud_cb` 的订阅已注释。

**2. `/cloud_registered` 只能有一个发布者**
两个 PCL 节点订阅 `/cloud_registered`。仿真里没有建图节点，由本包的
`cloud_relay.py` 把 `/livox/lidar`（`CustomMsg`，机体系）转成
`sensor_msgs/PointCloud2`（world 系）发布。**不要同时启动课程的
`cloud_register_mapper`**，否则两个发布者会让点云跳变。

```zsh
rostopic info /cloud_registered     # 期望只有 1 个 publisher: /cloud_relay
```

**3. 编译依赖**
`add_dependencies(dwa_node mission_msgs_generate_messages_cpp)` 与
`mission_vision_generate_messages_cpp` 必须保留：catkin 并行编译时若顺序错了会报
`Gate.h` / `FindPad.h` 找不到。

**4. 视觉段经验**
解码前先稳 2 秒（机身晃动时图像是模糊的）；0.6 m 以下冻结水平位置
（pad 占满画面，检测框中心不等于 pad 中心，越修越偏）。

---

## 常见问题

| 现象 | 处理 |
|---|---|
| `Resource not found: px4` | 没 `source champ.sh` |
| `Couldn't find executable named xxx.py` | `chmod +x src/*/scripts/*.py` |
| `mission_msgs` 找不到头文件 | `rm -rf build devel && catkin_make` |
| `near=100.00` 一直不变 | `/livox/lidar` 没数据，检查模型是否带雷达 |
| `near=0.00@0` | `bins` 一直是初始值，说明雷达回调从未被调用 |
| `/cloud_registered` 有 2 个发布者 | 关掉 `cloud_register_mapper`，只留 `cloud_relay` |
