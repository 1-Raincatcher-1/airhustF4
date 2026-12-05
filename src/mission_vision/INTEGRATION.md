# 给队友：mission_vision 整合说明

> 这个包只干一件事：**告诉你去哪降落**。
> 飞行还是你自己的节点负责。

---

## 1. 它提供什么

两个 ROS 服务（起节点后自动出现）：

| 服务 | 类型 | 作用 | 返回 |
|---|---|---|---|
| `/vision/decode_qr` | `std_srvs/Trigger` | 读一次下视相机，解二维码 | `success`, `message` = "doubao"/"qianwen"/"pangu" |
| `/vision/find_pad` | `mission_vision/FindPad` | 在画面里找指定的 pad | `found`, `x`, `y`, `confidence` |

**它自己会做**：订阅相机、订阅 odom、加载 YOLO 模型、把像素坐标换算成局部坐标。

**它不做**：不飞、不发设定点。**飞行完全由你的节点控制，不会和你抢控制权。**

---

## 2. 加进工作空间

```zsh
# ① 把 mission_vision 整个文件夹放到 5关/src/ 下
ls 5关/src/mission_vision

# ② 确认模型在
ls 5关/src/mission_vision/models/best.pt

# ③ 编译
cd 5关 && catkin_make && source devel/setup.zsh

# ④ 验证
rospack find mission_vision
rossrv list | grep FindPad
```

---

## 3. 改你的包（三处）

**`package.xml`** 加一行：

```xml
<depend>mission_vision</depend>
```

**`CMakeLists.txt`** 两处：

```cmake
find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  ...
  mission_vision              # ← 加
)

add_dependencies(your_node ${catkin_EXPORTED_TARGETS})   # ← 加
```

**你的 cpp** 里：

```cpp
#include <std_srvs/Trigger.h>
#include <mission_vision/FindPad.h>
```

---

## 4. 调用代码（直接抄）

```cpp
// ---- 成员变量 ----
ros::ServiceClient qr_cli_;
ros::ServiceClient pad_cli_;

// ---- 初始化 ----
qr_cli_  = nh.serviceClient<std_srvs::Trigger>("/vision/decode_qr");
pad_cli_ = nh.serviceClient<mission_vision::FindPad>("/vision/find_pad");

// ---- 解码（要重试！）----
std::string label;
for (int i = 0; i < 10 && label.empty(); ++i) {
    std_srvs::Trigger srv;
    if (qr_cli_.call(srv) && srv.response.success && !srv.response.message.empty())
        label = srv.response.message;
    else
        ros::Duration(0.5).sleep();
}

// ---- 找 pad ----
mission_vision::FindPad req;
req.request.label = label;
float tx = 0, ty = 0;
if (pad_cli_.call(req) && req.response.found && req.response.confidence > 0.4) {
    tx = req.response.x;      // 已经换算好的坐标
    ty = req.response.y;
}
```

---

## 5. ⚠️ 坐标系（最关键，今晚踩过的坑）

**`find_pad` 返回的是 MAVROS 的 local 坐标，和你的设定点同一个坐标系，可以直接用，不要再做任何偏移。**

但如果**你自己**写航点，必须知道：

```text
MAVROS local = Gazebo world + (9.5, 4)
```

因为无人机出生在 world `(-9.5, -4)`，PX4 把它当原点。

| 场地位置 | world | **local（航点要写这个）** |
|---|---|---|
| 起飞点 H | (-9.5, -4) | (0, 0) |
| 两个门 | x = -0.88 / 2.00 | **x = 8.62 / 11.5** |
| 方环 | (0.53, -4.94) | **(10.03, -0.94)** |
| 二维码 | (3.5, -4) | **(13.0, 0.0)** |
| 三个 pad | (5.5, -2/-4/-6) | **(15.0, 2/0/-2)** |

**如果航点填了 world 坐标，飞机会飞到场地外面。**

---

## 6. 推荐的接入时序

```text
你的状态机 ... 穿门/穿环完成
    ↓
① 飞到 (13.0, 0.0) 高度 1.3（二维码上方）
    ↓
② 等 2 秒                        ← 关键！机身在晃时解码必失败
    ↓
③ 调 /vision/decode_qr（最多重试 10 次，每次间隔 0.5 s）
    ↓ 成功 → label
④ 飞到 (15.0, 2.0) / (15.0, 0.0) / (15.0, -2.0) 之一：
   逐个悬停，调 /vision/find_pad(label)
   哪个 found=true 就停在哪
    ↓
⑤ 降到 z = 0.6
    ↓
⑥ 停止水平修正，只降高度（0.15 m 一步）
    ↓
⑦ z ≤ 0.15 → 切 AUTO.LAND → 等 disarm
```

**第 ⑥ 步别省**：低于 0.6 m 时 pad 会占满画面，检测框中心不再等于 pad 中心，继续修正会越修越偏。这个坑调了一晚上。

---

## 7. 启动方式

**只起视觉节点（推荐，飞行还归你的节点）**：

```zsh
roslaunch mission_vision vision.launch
```

**参数**（都在 launch 里）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `weights` | `models/best.pt` | 模型路径 |
| `conf` | 0.25 | 检测阈值 |
| `camera_topic` | 空 | 留空自动搜索，出问题就手动填 `/usb_cam/image_raw` |
| `sign_x` / `sign_y` | -1 / -1 | 像素→世界的方向，**已校准过**，别动 |

---

## 8. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `rosservice call` 说服务不存在 | 节点没起 / 没 source | `rosnode list` 看 `vision_node` 在不在 |
| `found=false, message="没有图像"` | 相机话题没对上 | `rostopic list \| grep image`，填进 `camera_topic` 参数 |
| `found=false` 但画面里有 pad | 飞机高度太高（pad 太小） | 降到 1.0–1.5 m |
| 解码一直失败 | 没对准 / 太高 / 还在晃 | 先等 2 秒；降到 1.3 m |
| 返回的 x,y 明显偏 | 相机朝向变了 | 告诉我，重新校准 `sign_x/sign_y` |

---

## 9. 边界

| 我负责 | 你负责 |
|---|---|
| `mission_vision` 包（服务、模型、坐标换算） | 整条飞行状态机 |
| `best.pt` 模型 | 避障、穿门/环、起飞降落 |
| 视觉精度调试 | 全流程串联和时序 |

**有接口问题随时找我改，不用自己改我的代码。**

---

## 10. 你机器上没有 ultralytics 怎么办（本次分工）

**结论：你不用装、不用跑视觉节点。** 分工改为：

```text
你：写 C++ 状态机（调两个服务）
我：在我的虚拟机上同时跑 仿真 + 视觉节点 + 你的节点
```

所以你要做的是：**把整个 catkin 包发给我**，我在我这边编译运行。

### 你可以先"假联调"（不需要模型和 OpenCV）

包里有个 `mock_vision.py`，它提供**和真节点一模一样的两个服务**，只返回假数据：

```zsh
rosrun mission_vision mock_vision.py _label:=qianwen _fail_times:=2
```

- `_fail_times:=2` 会故意让前两次解码失败，**逼你写重试逻辑**（真机就是这样的）
- 返回值：`decode_qr → "qianwen"`，`find_pad → (15.0, -2.0)`

用它把你的状态机从头跑到尾，跑通了再把 `mock_vision.py` 换成 `vision_node.py`，**你的代码一行都不用改**。

### 交给我之前请自检

- [ ] `catkin_make` 能通过
- [ ] 状态机里**没有任何节点同时发设定点**（视觉节点不发设定点，只有你的节点发）
- [ ] 视觉段之后能切 `AUTO.LAND` 并 disarm
- [ ] 所有航点用的是 **local 坐标**（见 §5 的表）
