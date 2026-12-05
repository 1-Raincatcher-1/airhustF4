#!/usr/bin/env bash
# 初始化：加执行权限 + 生成 catkin 入口 + 自检
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
PKG="$HERE/src/airhust_complete_mission"

echo "工作空间：$HERE"
echo

chmod +x "$HERE/install.sh" 2>/dev/null || true
[ -f "$PKG/scripts/spawn_random.py" ] && chmod +x "$PKG/scripts/spawn_random.py"
[ -f "$PKG/scripts/spawn_pillars.py" ] && chmod +x "$PKG/scripts/spawn_pillars.py"
for f in "$HERE"/src/mission_vision/scripts/*.py; do [ -f "$f" ] && chmod +x "$f"; done
echo "  ✓ 脚本已加可执行权限"

if [ ! -f "$HERE/src/CMakeLists.txt" ]; then
    cp /opt/ros/noetic/share/catkin/cmake/toplevel.cmake "$HERE/src/CMakeLists.txt"
    echo "  ✓ src/CMakeLists.txt 已生成"
else
    echo "  ✓ src/CMakeLists.txt 已存在"
fi

echo
echo "自检："
fail=0
chk() { if [ -e "$HERE/$1" ]; then echo "  ✓ $1"; else echo "  ✗ $1  缺失"; fail=1; fi; }
chk "src/airhust_complete_mission/CMakeLists.txt"
chk "src/airhust_complete_mission/src/dwa_node.cpp"
chk "src/airhust_complete_mission/models/iris_livox/model.sdf"
chk "src/airhust_complete_mission/worlds/mission.world"
chk "src/airhust_complete_mission/scripts/spawn_random.py"
chk "src/airhust_complete_mission/scripts/pillar_layouts.json"
chk "src/mission_msgs/msg/Gate.msg"
chk "src/mission_vision/models/best.pt"
chk "src/mission_vision/scripts/vision_node.py"

grep -q "PHASE 13 QR_DECODE" "$PKG/src/dwa_node.cpp" 2>/dev/null \
    && echo "  ✓ dwa_node 已含视觉段（phase 12~19）" \
    || { echo "  ✗ dwa_node 没有视觉段"; fail=1; }
grep -q "add_dependencies(dwa_node" "$PKG/CMakeLists.txt" 2>/dev/null \
    && echo "  ✓ CMakeLists 已含 add_dependencies" \
    || { echo "  ✗ CMakeLists 缺 add_dependencies"; fail=1; }
grep -q "iris_livox" "$PKG/launch/mission.launch" 2>/dev/null \
    && echo "  ✓ mission.launch 指向带雷达的模型" \
    || echo "  ! mission.launch 仍指向 iris_down_cam（没雷达）"

echo
if [ $fail -eq 0 ]; then
cat <<EOF
✅ 就绪，接下来：

   cd $HERE
   catkin_make
   source devel/setup.zsh

启动（4 个终端）：

   A: roslaunch airhust_complete_mission mission.launch
   B: roslaunch mission_vision vision.launch
   C: roslaunch airhust_complete_mission dwa.launch
   D: rostopic hz /livox/lidar          ← 确认雷达有数据
EOF
else
    echo "⚠️  有缺失项"
    exit 1
fi
