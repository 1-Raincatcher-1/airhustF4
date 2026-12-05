# mission_vision —— 第五关视觉模块（50 分）

> 职责：**二维码解码（10 分）+ 找到对应 pad 并降落（40 分）**。
> 交付物：一个 ROS 包 + 一个 `best.pt` 模型。

---

## 1. 包里有什么

```text
mission_vision/
├── package.xml
├── CMakeLists.txt
├── srv/FindPad.srv              ← 和队友的接口定义
├── config/vision_params.yaml
├── launch/
│   ├── vision.launch            ← 只起视觉节点（给队友调用）
│   └── mission_vision.launch    ← 视觉段完整任务（自己演示用）
├── scripts/
│   ├── vision_lib.py            ← 纯函数库（可单独跑，不用 ROS）
│   ├── vision_node.py           ← ROS 节点，提供两个服务
│   └── mission_vision.py        ← 完整飞行：起飞→QR→找pad→降落
└── models/best.pt               ← ★ 你要自己放进来
```

## 2. 两个服务（和队友的唯一接口）

```text
/vision/decode_qr   std_srvs/Trigger
    请求：无
    响应：success=True, message="doubao"        ← 解出的字符串

/vision/find_pad    mission_vision/FindPad
    请求：label="doubao"
    响应：found=True, x=5.50, y=-4.00, confidence=0.87
```

队友只要 `ros::ServiceClient` 调这两个，不需要关心你用什么模型、什么相机。

**调用示例（C++）**：

```cpp
ros::ServiceClient qr = nh.serviceClient<std_srvs::Trigger>("/vision/decode_qr");
std_srvs::Trigger srv;
if (qr.call(srv) && srv.response.success) label = srv.response.message;

ros::ServiceClient pad = nh.serviceClient<mission_vision::FindPad>("/vision/find_pad");
mission_vision::FindPad req;
req.request.label = label;
if (pad.call(req) && req.response.found) { tx = req.response.x; ty = req.response.y; }
```

---

## 3. 部署（10 分钟）

```zsh
# ① 把整个包拷进第五关工作空间
cp -r mission_vision ~/airhust_tutorial2026_ws-main/5关/src/airhust_complete_mission/../../src/
#   上面的路径不好懂，直接用这个：
#   ~/airhust_tutorial2026_ws-main/5关/src/
ls ~/airhust_tutorial2026_ws-main/5关/src/mission_vision

# ② 放模型（用你昨晚训的 smoke 或 pad3）
mkdir -p ~/airhust_tutorial2026_ws-main/5关/src/mission_vision/models
cp /path/to/best.pt ~/airhust_tutorial2026_ws-main/5关/src/mission_vision/models/best.pt

# ③ 编译
cd ~/airhust_tutorial2026_ws-main/5关
catkin_make
source devel/setup.zsh

# ④ 验证包和服务能被找到
rospack find mission_vision
rossrv list | grep FindPad
```

**注意**：`5关/src/` 下要有一个 `CMakeLists.txt`（catkin 入口）。没有的话：

```zsh
ln -s /opt/ros/noetic/share/catkin/cmake/toplevel.cmake ~/airhust_tutorial2026_ws-main/5关/src/CMakeLists.txt
```

---

## 4. 调试：三步，别跳

### 第 0 步：确认 Python 依赖（1 分钟）

```zsh
python3 -c "import cv2, numpy; print(cv2.__version__, numpy.__version__)"
python3 -c "from ultralytics import YOLO; print('yolo ok')"
```

第三关装过就不用再装。缺的话：

```zsh
pip install --proxy http://192.168.94.1:7890 ultralytics
```

### 第 1 步：不开 ROS，先测算法（最关键）

把你昨晚在 Windows 上训的模型和一张**仿真截图**拷进虚拟机，然后：

```zsh
cd ~/airhust_tutorial2026_ws-main/5关/src/mission_vision/scripts
python3 vision_lib.py /path/to/shot.png ../models/best.pt
```

期望输出：

```text
图像尺寸: (720, 1280, 3)
QR: ''
({'name': 'doubao', 'conf': 0.91, ...})
```

**这一步不通，后面全白搭。** 常见原因：

| 现象 | 原因 |
|---|---|
| `FileNotFoundError: best.pt` | 模型路径错 |
| 检测结果为空 | 模型没见过仿真实拍图（贴图增强和渲染差异） |
| 类别名不对 | 训练时 names 顺序错了 |

### 第 2 步：起视觉节点，看服务

```zsh
# 终端 A：仿真
roslaunch airhust_complete_mission mission.launch

# 终端 B：视觉节点
roslaunch mission_vision vision.launch

# 终端 C：测服务
rosservice call /vision/decode_qr "{}"
# → success: True  message: "qianwen"（飞机不在码上方时会失败，正常）

rosservice call /vision/find_pad "{label: 'doubao'}"
# → found: False  message: "画面里没有 doubao（检测到: 无）"
```

**这时飞机还在出生点，相机看不到 pad，服务返回"没有"是正常的。**

先确认节点起来了、相机话题对了：

```zsh
rostopic list | grep -i image          # 看视觉节点订阅了哪个
rostopic hz /usb_cam/image_raw         # 有频率吗
```

**看调试图**（最有用的工具）：

```zsh
rosrun rqt_image_view rqt_image_view
# 选 /vision/debug_image
```

### 第 3 步：跑完整视觉段

**先人工把飞机飞到视觉区**（或用 `route` 参数直线飞），然后：

```zsh
roslaunch mission_vision mission_vision.launch
```

看日志逐步推进：

```text
>>> PRESTREAM -> SET_OFFBOARD
>>> SET_OFFBOARD -> ARM
>>> ARM -> TAKEOFF
>>> TAKEOFF -> HOLD
>>> HOLD -> GOTO_QR
>>> GOTO_QR -> QR
解出二维码：doubao
>>> QR -> GOTO_PAD
[find_pad] found=True conf=0.87 doubao conf=0.87 像素(640,360) 世界(5.50,-4.00) 高度1.20
>>> CHECK_PAD -> DESCEND
>>> DESCEND -> LAND
```

---

## 5. 必须校准的一件事：像素→机身的符号

`pixel_to_body()` 里有两个符号参数，默认 `sign_x=-1, sign_y=-1`。
**相机怎么装、图像朝哪，只有实测才知道。**

**校准步骤**：

1. 把飞机悬停在某个 pad 的**正上方偏一点**（比如 pad 在画面右下角）
2. 调 `/vision/find_pad`，看返回的世界坐标
3. 对比真实位置：
   - 返回的 y 应该比实际位置**更小**（pad 在右 → 世界 y 更小）
   - 如果方向反了，就把 `sign_x` 或 `sign_y` 取反，重启节点再试

**符号一次校准，之后不用再动**（除非换相机）。

---

## 6. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `rosservice call` 报服务不存在 | 节点没起 / 没 source | `rosnode list` 看 vision_node 在不在 |
| `没有图像` | 相机话题选错 | 用 `_camera_topic:=实际话题` 参数指定 |
| 解码总是失败 | 飞机不在码正上方 / 高度太高 | 降到 1.2 m、对准 (3.5,-4) |
| find_pad 一直 found=False | 模型没训好 / 高度不对 | 先做第 1 步的单图测试 |
| 降落后发现降错 pad | 符号反了 / 类别搞混 | 校准符号；打印 `resp.detected` 看实际类别 |
| `catkin_make` 报 FindPad 找不到 | 没重新编译 | 删 `devel/` 重编 |

---

## 7. 和队友整合

**最省事的接法**：队友的主状态机在"视觉段"调两个服务，拿到 `(x, y)` 就去飞。

```text
队友：起飞 → 避障 → 穿门 → 到视觉区
你的节点：/vision/decode_qr → label
你的节点：/vision/find_pad → (x, y)
队友：飞到 (x, y, 1.2) → 下降 → 降落
```

**如果你的 `mission_vision.py` 已经能跑通全程**，也可以让队友直接用你的节点当"视觉段执行器"：
他们的状态机在视觉段调用 `/vision/run_segment`（需要的话我可以加这个服务）。

---

## 8. 答辩要能说清的三件事

1. **为什么必须训练模型**：三个 pad 位置固定但图案随机分配，二维码只给 label 不给位置，必须视觉识别。
2. **数据从哪来**：三张 pad 的贴图 + 旋转/透视/光照/噪声/换背景增强，生成 2700 张，不采集实拍。
3. **怎么保证降在图上**：先飞到目标上方 → 检测框中心与画面中心的偏差 → 换算成世界偏移 → 边降边修正 → 偏差足够小才落地。

---

## 9. 已知限制（诚实说明）

- 这份代码是**按接口写好的骨架 + 完整实现**，但**没有在真实仿真里跑过**（开发机上没有 ROS）。
- 第一次运行大概率会遇到：相机话题名不对、符号反了、高度参数要调 —— 都属正常，按 §5 校准。
- `mission_vision.py` 的飞行参数（`cruise_z`、`hold_sec`）要按实际地图微调。
