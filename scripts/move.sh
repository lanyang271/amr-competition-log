#!/bin/bash
# ============================================================
# 小车运动入口
#
# 【用法一】不带参数，执行下面的 DEFAULT_ARGS（最省事）
#     ./move.sh
#
# 【用法二】临时指定动作，覆盖 DEFAULT_ARGS
#     ./move.sh forward 2
#     ./move.sh back 1.5
#     ./move.sh left 1
#     ./move.sh right 1
#     ./move.sh stop
#     ./move.sh forward 2 --speed 0.1
# ============================================================

# ============ ↓↓↓ 改这里：默认动作 ↓↓↓ ============
DEFAULT_ARGS="forward 2"
# 常用写法：
#   DEFAULT_ARGS="forward 2"               前进 2 秒
#   DEFAULT_ARGS="back 1.5"                后退 1.5 秒
#   DEFAULT_ARGS="left 1"                  左转 1 秒
#   DEFAULT_ARGS="right 1"                 右转 1 秒
#   DEFAULT_ARGS="forward 2 --speed 0.1"   前进 2 秒，速度 0.1 m/s
#   DEFAULT_ARGS="seq"                     跑 motion.py 里的 MOVES 序列
#   DEFAULT_ARGS="stop"                    停车
# ============ ↑↑↑ 改这里 ↑↑↑ ====================

# ============ ↓↓↓ 改这里：连续动作（填了就以它为准）↓↓↓ ============
# 留空 = 用上面的 DEFAULT_ARGS
# 填了 = 一次跑完整个动作序列，段与段之间不停车，只在最后停一次
#   格式：逗号分隔，每段是「动作名 秒数 [速度]」
#   例：STEPS="forward 2, back 1.5, left 1, right 1"
#       STEPS="forward 1.5 0.1, left 1 0.4, back 1.5"
STEPS=""
# ============ ↑↑↑ 改这里 ↑↑↑ ====================

if [ $# -eq 0 ]; then
  if [ -n "$STEPS" ]; then
    set -- --steps "$STEPS"
    echo "[move.sh] 未指定参数，执行连续动作: $STEPS"
  else
    set -- $DEFAULT_ARGS
    echo "[move.sh] 未指定参数，执行默认动作: $DEFAULT_ARGS"
  fi
fi

if [ $# -eq 0 ]; then
  set -- $DEFAULT_ARGS
  echo "[move.sh] 未指定参数，执行默认动作: $DEFAULT_ARGS"
fi

cd /home/pi/WS49_MobileRobot || { echo "找不到工作空间 /home/pi/WS49_MobileRobot"; exit 1; }

# DDS 配置必须和 run_robot.sh 完全一致，否则发的指令底层可能收不到/收不全
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml

. install/setup.bash

export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:${LD_LIBRARY_PATH}

exec python3 /home/pi/motion.py "$@"
