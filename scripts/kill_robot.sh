#!/bin/bash
# 干净地停掉底层（避免 pkill -f 误伤 SSH 会话自身）
pkill -f "lib/control_layer/controller_node" 2>/dev/null
pkill -f "lidar_bridge/cmd_vel_watchdog.py" 2>/dev/null
pkill -f "lidar_bridge/lidar_bridge.py" 2>/dev/null
sleep 2
LEFT=$(pgrep -f "lib/control_layer/controller_node|lidar_bridge/cmd_vel_watchdog.py" | wc -l)
echo "残留进程数: $LEFT"
