#!/bin/bash
# ============================================================
# 小车运动入口（走 /chassis_ctrl 高层通道，能停住）
#
# 为什么不用老的 /cmd_vel：
#   那条通道在在这台车上存在「速度锁存」bug（发 0 不生效），
#   而且会把速度一起写进升降轴/转盘，导致纵轴暴走。
#   现在全部改走 /chassis_ctrl，取消即停，实测有效。
#
# 【用法一】不带参数，执行下面的 DEFAULT_ARGS
#     sudo ./move.sh
#
# 【用法二】临时指定动作
#     前进/后退用「厘米」：
#     sudo ./move.sh fwd 100         前进 100cm
#     sudo ./move.sh back 50         后退 50cm
#     转向用「度」，正=左转，负=右转：
#     sudo ./move.sh turn 90         左转 90 度
#     sudo ./move.sh turn -45        右转 45 度
#     连续动作：
#     sudo ./move.sh seq "fwd 100, turn -90, fwd 50"
#     临时改速度（百分比 0~100）：
#     sudo ./move.sh fwd 100 --speed 15
#
# 【重要】第一次用之前必须先标定，否则 fwd 100 不准：
#     python3 /home/pi/drive.py calib-fwd --t 3      # 走 3 秒，拿卷尺量
#     python3 /home/pi/drive.py calib-set --cm 62    # 填量到的厘米数
# ============================================================

# ============ ↓↓↓ 改这里：默认动作 ↓↓↓ ============
DEFAULT_ARGS="fwd 100"
# 常用写法（单位：厘米 / 度）：
#   DEFAULT_ARGS="fwd 100"                     前进 100 厘米
#   DEFAULT_ARGS="back 50"                     后退 50 厘米
#   DEFAULT_ARGS="turn 90"                     左转 90 度
#   DEFAULT_ARGS="turn -90"                    右转 90 度
#   DEFAULT_ARGS="fwd 100 --speed 15"          前进 100cm，速度 15%
# ============ ↑↑↑ 改这里 ↑↑↑ ====================

# ============ ↓↓↓ 改这里：连续动作（填了就以它为准）↓↓↓ ============
# 留空 = 用上面的 DEFAULT_ARGS
# 填了 = 一次跑完整个序列，每段结束都会停住，段间停顿 0.4 秒
#   格式：逗号分隔，每段「动作名 数值」
#   例：STEPS="fwd 100, turn -90, fwd 50"
#       STEPS="fwd 50, turn 90, fwd 50, turn 90"
STEPS=""
# ============ ↑↑↑ 改这里 ↑↑↑ ====================

if [ $# -eq 0 ]; then
  if [ -n "$STEPS" ]; then
    echo "[move.sh] 执行连续动作: $STEPS"
    set -- seq "$STEPS"
  else
    echo "[move.sh] 执行默认动作: $DEFAULT_ARGS"
    set -- $DEFAULT_ARGS
  fi
fi

cd /home/pi/WS49_MobileRobot || { echo "找不到工作空间 /home/pi/WS49_MobileRobot"; exit 1; }

# DDS 配置必须和 run_robot.sh 完全一致，否则发指令底层收不到
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml

. install/setup.bash

export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:${LD_LIBRARY_PATH}

exec python3 /home/pi/drive.py "$@"
