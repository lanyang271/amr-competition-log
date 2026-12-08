#!/bin/bash
# ============================================================
# 小车环境自动配置（一次性，可重复执行）
#   1. 系统级库路径    —— 任何用户、任何 shell 都能找到厂商库
#   2. DDS 跨用户互通  —— root 与 pi 互相看得见（改走 UDP）
#   3. 统一入口脚本    —— 一条命令起整套，不必记 env
# ============================================================
set -e

echo "============================================================"
echo " [1/4] 系统级动态库路径"
echo "============================================================"
sudo tee /etc/ld.so.conf.d/95-robot-vendor.conf >/dev/null <<'EOF'
/usr/local/lib/studica_drivers
/usr/local/lib/vmxpi
/usr/local/lib/robotgenius
EOF
sudo ldconfig
echo "  写入 /etc/ld.so.conf.d/95-robot-vendor.conf"
sudo ldconfig -p | grep -E 'studica|vmxpi' | sed 's/^/    /'

echo
echo "============================================================"
echo " [2/4] DDS 配置（禁用 SHM，改走 UDP）"
echo "============================================================"
sudo mkdir -p /etc/robot
sudo tee /etc/robot/fastdds_udp_only.xml >/dev/null <<'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_only</transport_id>
      <type>UDPv4</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only_participant" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>udp_only</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
echo "  写入 /etc/robot/fastdds_udp_only.xml"

# 系统级环境变量：所有用户都生效
sudo tee /etc/profile.d/robot_env.sh >/dev/null <<'EOF'
# 小车机器人环境（统一维护）
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
EOF
sudo chmod 644 /etc/profile.d/robot_env.sh
echo "  写入 /etc/profile.d/robot_env.sh"

echo
echo "============================================================"
echo " [3/5] 车队统一入口脚本"
echo "============================================================"
sudo tee /usr/local/bin/roboten >/dev/null <<'SCRIPT'
#!/bin/bash
# 小车统一环境入口
#   roboten <命令...>   在当前身份下加载完整环境后执行
#   roboten             打印当前环境自检结果
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
export LD_LIBRARY_PATH=/opt/ros/humble/lib:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/opt/rviz_ogre_vendor/lib:/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/usr/local/lib/robotgenius:${LD_LIBRARY_PATH}
source /opt/ros/humble/setup.bash
if [ -f ${WS_DIR:-$HOME/WS49_MobileRobot}/install/setup.bash ]; then
  source ${WS_DIR:-$HOME/WS49_MobileRobot}/install/setup.bash
fi

if [ $# -eq 0 ]; then
  echo "=========== 环境自检 ==========="
  echo "用户        : $(id -un) (uid=$(id -u))"
  echo "ROS_DISTRO  : ${ROS_DISTRO:-未加载}"
  echo "RMW         : $RMW_IMPLEMENTATION"
  echo "DDS profile : $FASTRTPS_DEFAULT_PROFILES_FILE"
  echo -n "厂商库      : "
  if ldconfig -p | grep -q libstudica_drivers; then echo "studica OK"; else echo "studica 缺失"; fi
  echo -n "底盘节点    : "
  if ldd /opt/ros/humble/lib/control_layer/controller_node 2>&1 | grep -q 'not found'; then
    echo "缺少依赖"
    ldd /opt/ros/humble/lib/control_layer/controller_node 2>&1 | grep 'not found' | sed 's/^/    /'
  else
    echo "依赖完整"
  fi
  echo -n "euid        : "
  if [ "$(id -u)" -eq 0 ]; then echo "0（可启动底盘）"; else echo "$(id -u)（底盘节点会拒绝，需 sudo）"; fi
  exit 0
fi

exec "$@"
SCRIPT
sudo chmod 755 /usr/local/bin/roboten
echo "  写入 /usr/local/bin/roboten"

echo
echo "============================================================"
echo " [4/5] 把环境写进 pi 的 .bashrc（替换旧的两行）"
echo "============================================================"
# 清掉旧的裸 LD_LIBRARY_PATH 追加，避免重复叠加
sed -i '/^export LD_LIBRARY_PATH=\/usr\/local\/lib\/studica_drivers/d' ${HOME}/.bashrc
sed -i '/^export LD_LIBRARY_PATH=\$LD_LIBRARY_PATH:\/usr\/local\/lib\/vmxpi/d' ${HOME}/.bashrc

if ! grep -q 'robot_env_marker' ${HOME}/.bashrc; then
  cat >> ${HOME}/.bashrc <<'EOF'

# >>> robot_env_marker >>>
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/usr/local/lib/robotgenius:${LD_LIBRARY_PATH}
# <<< robot_env_marker <<<
EOF
  echo "  已写入 .bashrc"
else
  echo "  .bashrc 已存在配置块，跳过"
fi

echo
echo "============================================================"
echo " [5/5] 验证"
echo "============================================================"
echo "--- pi 身份自检 ---"
/usr/local/bin/roboten
echo
echo "--- root 身份自检 ---"
sudo /usr/local/bin/roboten
