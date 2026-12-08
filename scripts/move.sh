#!/bin/bash
# 小车运动便捷入口（自动带好所有环境变量）
#
# 用法：
#   sudo /home/pi/move.sh forward 2
#   sudo /home/pi/move.sh back 1.5
#   sudo /home/pi/move.sh left 1
#   sudo /home/pi/move.sh right 1
#   sudo /home/pi/move.sh stop
#   sudo /home/pi/move.sh                # 跑 motion.py 里编辑好的 MOVES 序列
#
# 想改动作：编辑 /home/pi/motion.py 顶部的 MOVES 列表（或用命令行单动作）

cd /home/pi/WS49_MobileRobot || { echo "找不到工作空间 /home/pi/WS49_MobileRobot"; exit 1; }

# DDS 配置必须和 run_robot.sh 完全一致，否则发的指令底层可能收不到/收不全
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml

. install/setup.bash

export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:${LD_LIBRARY_PATH}

exec python3 /home/pi/motion.py "$@"
