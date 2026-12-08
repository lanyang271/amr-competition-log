#!/bin/bash
# ============================================================
# 比赛任务入口
#
#   run_task.sh <路线名> [附加参数]   启动路线：先独立运行，再「按 Enter 开始」
#   run_task.sh list                  列出可用路线
#   run_task.sh dry <路线名>          只打印动作计划，不动车
#   run_task.sh status                查看运行器是否在跑
#   run_task.sh log                   实时看日志
#   run_task.sh stop                  安全停车（取消当前动作并保持红灯）
#   run_task.sh end                  演示结束后收尾：结束运行器、灯塔熄灭
#   run_task.sh calib ...             透传给 drive.py 做标定，例如 calib calib-show
#
# 比赛时的用法（对应评分流程）：
#   1. 布置场地、把车放进起始区
#   2. sudo /home/pi/lidar_bridge/run_robot.sh        启动底层（只需一次）
#   3. /home/pi/run_task.sh D_return                  运行器独立运行，亮黄灯待机
#   4. 举手请裁判，等裁判喊「3、2、1 开始」
#   5. 在电脑上按 Enter —— 之后手不要碰电脑和机器人
#   6. 结束后告诉裁判「该项演示完成」
#   7. /home/pi/run_task.sh end                       裁判记录完红灯后收尾
#   8. 下一个项目：重复 3~6（会自动结束上一个运行器）
#
# 为什么运行器要独立运行：
#   停车靠「计时后取消」，程序若随 SSH 断开一起被杀，车就停不下来。
#   setsid 让程序不依赖 SSH 会话，SSH 断了它也会跑完并自己停车。
# ============================================================

PI_DIR=/home/pi
TASK_DIR=$PI_DIR/task
PID_FILE=$TASK_DIR/pid
STOP_FILE=$TASK_DIR/STOP

setup_env() {
  cd $PI_DIR/WS49_MobileRobot || { echo "找不到工作空间 $PI_DIR/WS49_MobileRobot"; exit 1; }
  # DDS 配置必须和 run_robot.sh 完全一致，否则发指令底层收不到
  export ROS_DOMAIN_ID=0
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
  . install/setup.bash
  export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:${LD_LIBRARY_PATH}
}

runner_pid() {
  [ -f "$PID_FILE" ] || return 1
  local pid
  pid=$(cat "$PID_FILE" 2>/dev/null)
  [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || return 1
  echo "$pid"
}

cmd_list() {
  python3 - <<'EOF'
import json
with open("/home/pi/routes.json", encoding="utf-8") as f:
    routes = json.load(f)
for name, item in routes.items():
    if name.startswith("_"):
        continue
    print(f"{name:20s} {item.get('desc', '')}")
    for s in item.get("steps", []):
        print(f"{'':20s}   - {s}")
EOF
}

cmd_start() {
  local route="$1"
  shift
  mkdir -p "$TASK_DIR"
  local old_pid
  if old_pid=$(runner_pid); then
    echo "[run_task] 结束上一个运行器 (PID $old_pid)"
    touch "$STOP_FILE"
    sleep 1
    kill "$old_pid" 2>/dev/null
    sleep 1
  fi
  local logf=$TASK_DIR/log_$(date +%Y%m%d_%H%M%S).txt
  rm -f "$PID_FILE"
  setsid python3 $PI_DIR/run_task.py --route "$route" "$@" </dev/null >>"$logf" 2>&1 &
  sleep 3
  local pid
  if ! pid=$(runner_pid); then
    echo "[run_task] 运行器没能启动，日志："
    cat "$logf"
    exit 1
  fi
  echo "[run_task] 运行器已在板上独立运行 PID=$pid，日志 $logf"
  echo "[run_task] 当前黄灯待机。举手请裁判，听到「开始」后再按 Enter。"
  read -r -p "按 Enter 开始演示（Ctrl-C 取消）... " _
  touch "$TASK_DIR/GO"
  echo "[run_task] 已开始，手请离开电脑和机器人。"
  tail -f --pid="$pid" "$logf"
  echo "[run_task] 运行器已结束。请告诉裁判：该项演示完成。"
}

cmd_stop() {
  local pid
  touch "$STOP_FILE"
  if pid=$(runner_pid); then
    echo "[run_task] 已发停车信号 (PID $pid)，并保持红灯"
  else
    echo "[run_task] 没有在跑的运行器"
  fi
}

cmd_end() {
  local pid
  if pid=$(runner_pid); then
    touch "$STOP_FILE"
    kill -TERM "$pid" 2>/dev/null
    # 最多等 8 秒让它自己退出；停车已在 STOP 标志里完成，这里只是收尾
    local i
    for i in $(seq 1 16); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.5
    done
    kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null
    echo "[run_task] 运行器已结束，灯塔熄灭"
  else
    echo "[run_task] 没有在跑的运行器"
  fi
  rm -f "$STOP_FILE" "$PID_FILE"
}

cmd_status() {
  local pid
  if pid=$(runner_pid); then
    echo "[run_task] 运行器在跑 PID=$pid"
    ps -o pid,etime,cmd -p "$pid"
  else
    echo "[run_task] 没有在跑的运行器"
  fi
}

cmd_log() {
  local logf
  logf=$(ls -t "$TASK_DIR"/log_*.txt 2>/dev/null | head -1)
  [ -n "$logf" ] || { echo "没有日志"; exit 1; }
  echo "$logf"
  tail -n 40 -f "$logf"
}

case "$1" in
  list)   cmd_list ;;
  status) cmd_status ;;
  stop)   cmd_stop ;;
  end)    cmd_end ;;
  log)    cmd_log ;;
  dry)    shift; setup_env; python3 $PI_DIR/run_task.py --route "$1" --dry "${@:2}" ;;
  calib)  shift; setup_env; python3 $PI_DIR/drive.py "$@" ;;
  -h|--help|"") sed -n '3,27p' "$0" ;;
  *)      setup_env; cmd_start "$@" ;;
esac
