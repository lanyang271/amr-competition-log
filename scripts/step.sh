#!/bin/bash
# ============================================================
# 手动走一段（不用导航，开环按时间/距离走）
#
#   step.sh fwd 50                前进 50cm（默认走 pwm 通道，实测量过：50% 3秒=75cm）
#   step.sh action fwd 50         改用底盘高层接口通道
#   step.sh back 30               后退 30cm
#   step.sh turn 90               左转 90 度（负=右转）
#   step.sh time 2.0              直接按秒走（不信标定时用）
#   step.sh seq "fwd 50, wait 1, turn -90, fwd 30"
#   step.sh rpm 50                用「四轮直写转速」通道前进 50cm
#   step.sh fwd 50 --rpm          同上，另一种写法
#   step.sh calib-fwd --t 2       标定：走 2 秒，量完再 calib-set
#   step.sh calib-set --cm 40 --t 2
#   step.sh calib-show
#   step.sh calib fwd             标定向导：走 2 秒，然后输入量到的厘米数
#   step.sh calib turn            标定向导：转 2 秒，然后输入量到的角度
#   step.sh stop                  立即取消动作并四轮归零
#   step.sh check                 自检：走 0.5 秒，确认车会动
#
# 为什么一定要用这个脚本，而不是直接 python3 /home/pi/step.py：
#   这台车上有两个 python（系统 3.10 装了 ROS，miniconda 3.8 没有）。
#   终端里要是 conda 环境激活了，python3 就会跑到 3.8 上，报
#   "No module named 'rclpy._rclpy_pybind11'"。本脚本强制用系统 python3，
#   并对齐底层使用的 DDS 配置。
# ============================================================

PI_DIR=/home/pi
PY=/usr/bin/python3

setup_env() {
  cd $PI_DIR/WS49_MobileRobot 2>/dev/null || { echo "找不到 $PI_DIR/WS49_MobileRobot"; exit 1; }
  export ROS_DOMAIN_ID=0
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
  . install/setup.bash
  export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:${LD_LIBRARY_PATH}
  # 避免 conda 的 python/库抢先
  export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
  export PYTHONNOUSERSITE=1
}

setup_env

case "$1" in
  calib)
    shift
    exec $PY $PI_DIR/calib_wizard.py "$@"
    ;;
  stop)
    exec $PY $PI_DIR/step.py stop
    ;;
  ""|-h|--help|help)
    sed -n '3,22p' "$0"
    exit 0
    ;;
  rpm)
    shift
    exec $PY $PI_DIR/step.py "$@" --channel rpm
    ;;
  action)
    shift
    exec $PY $PI_DIR/step.py "$@" --channel action
    ;;
  *)
    # --rpm 写在任意位置都能识别
    ARGS=()
    for a in "$@"; do
      if [ "$a" = "--rpm" ]; then ARGS+=(--channel rpm); else ARGS+=("$a"); fi
    done
    exec $PY $PI_DIR/step.py "${ARGS[@]}"
    ;;
esac
