# 机器人环境固化脚本

解决两个反复出现、每次都要手动救的问题。

## 问题一：ssh 非交互时找不到厂商库

**现象**：`ssh robot 'python3 xxx.py'` 报一堆 `cannot open shared object file: librclcpp.so`、`libstudica_drivers.so not found`。

**但库明明在**（`/usr/local/lib/studica_drivers/libstudica_drivers.so`），交互式登录跑同一个命令又正常。

**原因**：这些路径只写在 `~/.bashrc` 末尾：

```bash
export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:$LD_LIBRARY_PATH
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/vmxpi
```

而 `.bashrc` 开头通常有「非交互则提前 return」的保护，ssh 直接执行命令时根本走不到这两行。

**修法**：写进系统级配置 `/etc/ld.so.conf.d/`，交给 `ldconfig` 缓存。这样任何用户、任何 shell 都能找到，不依赖环境变量。

```bash
# /etc/ld.so.conf.d/95-robot-vendor.conf
/usr/local/lib/studica_drivers
/usr/local/lib/vmxpi
/usr/local/lib/robotgenius
```

```bash
sudo ldconfig
ldconfig -p | grep studica   # 验证已进缓存
```

## 问题二：root 和 pi 互相看不见 ROS 节点

**现象**：
- 底盘节点硬编码检查 `euid == 0`，不 root 起不来（`Sorry, you don't have permission` / `VMXPi failed to open`）
- 但 root 起的节点，pi 侧的 `ros2 node list` 是**空的**
- 反过来也一样

**排查过但都不是原因**：`ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION`、网络配置。

**真正的原因**：**FastDDS 共享内存段 `/dev/shm/fastrtps_*` 权限是 `0600` + 属主隔离。**

```
-rw------- 1 root root 549408 fastrtps_5e1c5286b35faceb   ← root 建的
-rw------- 1 pi   pi   549408 fastrtps_7ed1c97edb0aed68   ← pi 建的
```

两边的段互相读不到 → SHM 传输直接断掉 → 两个身份彻底看不见彼此。

**修法**：改用 UDP，绕开 SHM。

```xml
<!-- /etc/robot/fastdds_udp_only.xml -->
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_only</transport_id>
      <type>UDPv4</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only_participant" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>udp_only</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
```

配合环境变量：

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robot/fastdds_udp_only.xml
```

**验证**（用 `dds_probe.py`，双向都要测）：

```bash
# root 发 → pi 收
sudo roboten python3 dds_probe.py talk ROOT &
roboten python3 dds_probe.py listen PI
# 期望：listener 收到 60~90 条 hello-from-ROOT

# pi 发 → root 收
roboten python3 dds_probe.py talk PI &
sudo roboten python3 dds_probe.py listen ROOT
```

实测：root→pi 收 80/120，pi→root 收 65/120，双向通。

## 走过的弯路：capability 方案行不通

想让 `pi` 用户免 sudo 跑底盘节点（`control_layer/controller_node`），试过：

```bash
sudo setcap 'cap_dac_override,cap_dac_read_search+ep' /opt/ros/humble/lib/control_layer/controller_node
```

**两个问题都过不去：**

1. **加了 capability 后动态链接器进入 secure mode，直接忽略 `LD_LIBRARY_PATH`**，反而报 `librclcpp_lifecycle.so not found`——比不加更糟
2. 该库硬编码检查 `euid == 0`（`strings` 里能搜到 `Does this application have root privileges?`），而 **capability 不改变 euid**，照样拒绝

**结论：`control_layer` 只能 root 跑。** 已用 `setcap -r` 撤销，二进制恢复正常。

## 用法

```bash
# 一次性配置（可重复执行，幂等）
bash setup_robot_env.sh

# 之后
roboten                  # 打印环境自检
roboten ros2 node list   # 加载完整环境后执行任意命令
sudo roboten             # root 身份自检
```

`roboten` 自检输出示例：

```
=========== 环境自检 ===========
用户        : root (uid=0)
ROS_DISTRO  : humble
RMW         : rmw_fastrtps_cpp
DDS profile : /etc/robot/fastdds_udp_only.xml
厂商库      : studica OK
底盘节点    : 依赖完整
euid        : 0（可启动底盘）
```

## 一键启动

`run_robot.sh` 在启动前做四项检查，避免「起了但跑不起来」：

1. root 权限（不是 root 直接拒绝并提示怎么用）
2. 底盘节点依赖完整性（`ldd | grep 'not found'`）
3. 雷达设备 `/dev/lidar_front` 是否存在
4. **残留进程告警**（防串口争用——两个雷达驱动同时抢 `/dev/ttyUSB0` 是常见事故）

```bash
sudo run_robot.sh --dry          # 只检查不启动
sudo run_robot.sh                # 正常启动
sudo run_robot.sh --no-bridge    # 切厂商雷达驱动
```

> **踩坑**：脚本里**不能开 `set -u`**。`/opt/ros/humble/setup.bash` 第 8 行会引用未定义的 `AMENT_TRACE_SETUP_FILES`，直接报 `unbound variable` 退出。用 `set +u`。
