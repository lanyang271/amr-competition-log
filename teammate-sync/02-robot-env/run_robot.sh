#!/bin/bash
# ============================================================
# 小车一键启动（安全层 + 雷达桥接 + 底盘）
# 用法：
#   sudo ~/lidar_bridge/run_robot.sh              正常启动
#   sudo ~/lidar_bridge/run_robot.sh --dry        只做检查，不启动
#   sudo ~/lidar_bridge/run_robot.sh --no-bridge  用厂商雷达驱动
# ============================================================
# 注意：不能开 set -u，ROS 的 setup.bash 会引用未定义变量
set +u

# ---- 环境（必须显式设置，非交互 shell 读不到 .bashrc）----
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
export LD_LIBRARY_PATH=/opt/ros/humble/lib:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/opt/rviz_ogre_vendor/lib:/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/usr/local/lib/robotgenius:${LD_LIBRARY_PATH:-}
source /opt/ros/humble/setup.bash
source ${WS_DIR:-$HOME/WS49_MobileRobot}/install/setup.bash

WS=${WS_DIR:-$HOME/WS49_MobileRobot}

echo "============================================================"
echo " 小车启动检查"
echo "============================================================"

# ---- 1 root 检查 ----
if [ "$(id -u)" -ne 0 ]; then
  echo "  ✗ 必须以 root 运行（底盘 VMX-pi 需要）"
  echo "    请执行: sudo $0 $*"
  exit 1
fi
echo "  ✓ 权限: root"

# ---- 2 依赖检查 ----
if ldd /opt/ros/humble/lib/control_layer/controller_node 2>&1 | grep -q 'not found'; then
  echo "  ✗ 底盘节点依赖不全:"
  ldd /opt/ros/humble/lib/control_layer/controller_node 2>&1 | grep 'not found' | sed 's/^/      /'
  exit 1
fi
echo "  ✓ 底盘节点依赖: 完整"

# ---- 3 雷达设备 ----
if [ -e /dev/lidar_front ]; then
  echo "  ✓ 前雷达: /dev/lidar_front"
else
  echo "  ✗ 前雷达设备不存在，检查 USB 与 udev 规则"
  ls /dev/ttyUSB* 2>/dev/null | sed 's/^/      /'
fi

# ---- 4 残留进程检查（防止串口争用）----
STALE=$(pgrep -f 'lidar_bridge.py|controller_node|cmd_vel_watchdog' 2>/dev/null | wc -l)
if [ "$STALE" -gt 0 ]; then
  echo "  ⚠ 发现 $STALE 个残留进程，可能抢串口："
  pgrep -af 'lidar_bridge.py|controller_node|cmd_vel_watchdog' 2>/dev/null | sed 's/^/      /'
  echo "    建议先执行: sudo pkill -f lidar_bridge.py; sudo pkill -f controller_node"
fi

echo "============================================================"

if [ "${1:-}" = "--dry" ]; then
  echo "  仅检查模式，不启动"
  exit 0
fi

ARGS=""
if [ "${1:-}" = "--no-bridge" ]; then
  ARGS="use_lidar_bridge:=false"
  echo "  模式: 厂商雷达驱动"
else
  echo "  模式: 直连桥接（默认）"
fi
echo "  安全层: 启用（0.4s 超时自停）"
echo "============================================================"
echo "  ⚠ 车会响应 /cmd_vel！确认周围有空间、手边能到急停"
echo "  停止: Ctrl-C 或另开终端 sudo pkill -f controller_node"
echo "============================================================"
echo

exec ros2 launch application_layer actuator.launch.py $ARGS
