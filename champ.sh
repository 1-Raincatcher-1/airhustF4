#!/usr/bin/env bash
# ============================================================
#  环境初始化：source 本文件
#      source champ.sh
#
#  ⚠️ 同时支持 zsh 和 bash：会自动选 setup.zsh / setup.bash
#     （zsh 里 source setup.bash 会报 "no such file: .../setup.sh"）
#
#  做四件事：
#    ① ROS 本体
#    ② 外部工作空间（simulation / livox_ros_driver2 / livox_laser_simulation）
#    ③ 本工作空间 + PX4 + Gazebo 插件路径
#    ④ 自检
#
#  外部工作空间不在常见位置时手动指定：
#      EXTERNAL_WS=/你的路径 source champ.sh
# ============================================================

# ---------- 0. 判断当前是哪个 shell，选对应的 setup 文件 ----------
if [ -n "${ZSH_VERSION:-}" ]; then
    _SETUP="setup.zsh"
else
    _SETUP="setup.bash"
fi

# 定位本脚本所在目录（zsh / bash 通用）
if [ -n "${ZSH_VERSION:-}" ]; then
    _this="${(%):-%x}"
else
    _this="${BASH_SOURCE[0]:-$0}"
fi
WS_DIR="$(cd "$(dirname "$_this")" 2>/dev/null && pwd)"
echo "本工作空间: $WS_DIR"
echo "shell: ${ZSH_VERSION:+zsh}${BASH_VERSION:+bash}  → 使用 $_SETUP"

# ---------- 1. ROS 本体 ----------
if [ -f "/opt/ros/noetic/$_SETUP" ]; then
    source "/opt/ros/noetic/$_SETUP"
else
    echo "❌ 没找到 /opt/ros/noetic/$_SETUP，ROS 没装？"
    return 1 2>/dev/null || exit 1
fi

# ---------- 2. 外部工作空间 ----------
_ws_has_pkgs() {
    [ -d "$1/src/simulation" ] || [ -d "$1/src/livox_ros_driver2" ]
}

_ext=""
if [ -n "${EXTERNAL_WS:-}" ] && [ -f "$EXTERNAL_WS/devel/$_SETUP" ]; then
    _ext="$EXTERNAL_WS"
else
    for cand in \
        "$HOME/airhust_ws" \
        "$HOME/catkin_ws" \
        "$HOME/aiwa_ws" \
        "$HOME/ros_ws" \
        "$HOME/ws" \
        "$HOME/Desktop/l5ws" \
        "$HOME/Desktop/airhust_ws"
    do
        if [ -f "$cand/devel/$_SETUP" ] && _ws_has_pkgs "$cand"; then
            _ext="$cand"
            break
        fi
    done
fi

if [ -z "$_ext" ]; then
    for cand in $(find "$HOME" -maxdepth 4 -type d -name devel 2>/dev/null | head -20); do
        ws="$(dirname "$cand")"
        if [ -f "$ws/devel/$_SETUP" ] && _ws_has_pkgs "$ws"; then
            _ext="$ws"
            break
        fi
    done
fi

if [ -n "$_ext" ]; then
    source "$_ext/devel/$_SETUP"
    echo "外部工作空间: $_ext"
else
    echo "⚠️  没找到外部工作空间（需要 simulation / livox_ros_driver2 / livox_laser_simulation）"
    echo "   手动指定： EXTERNAL_WS=/你的路径 source champ.sh"
fi

# ---------- 3. 本工作空间 ----------
if [ -f "$WS_DIR/devel/$_SETUP" ]; then
    source "$WS_DIR/devel/$_SETUP"
else
    echo "⚠️  $WS_DIR/devel 还不存在，先 cd $WS_DIR && catkin_make"
fi

# ---------- 4. PX4 ----------
for p in "$HOME/PX4-Autopilot" "$HOME/PX4_Firmware" "$HOME/PX4-Autopilot-main"; do
    if [ -d "$p" ]; then
        export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$p
        export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$p/Tools/sitl_gazebo
        echo "PX4: $p"
        break
    fi
done

# ---------- 5. Gazebo 插件路径（雷达 .so）----------
if [ -n "$_ext" ] && [ -d "$_ext/devel/lib" ]; then
    export GAZEBO_PLUGIN_PATH=$GAZEBO_PLUGIN_PATH:$_ext/devel/lib
fi

# ---------- 6. 自检 ----------
echo "--- 自检 ---"
_miss=0
for pkg in roscpp mavros_msgs px4 simulation livox_ros_driver2 livox_laser_simulation; do
    if rospack find "$pkg" >/dev/null 2>&1; then
        echo "  ✓ $pkg"
    else
        echo "  ✗ $pkg  （缺这个包，对应功能会不可用）"
        _miss=1
    fi
done
if [ $_miss -eq 0 ]; then
    echo "✅ 环境完整，可以 roslaunch 了"
else
    echo "⚠️  有缺失，见上面 ✗"
fi
echo "------------"
