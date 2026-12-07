# 自主移动机器人竞赛备赛工作记录

> 第四届全国技能大赛上海市选拔赛（世赛选拔项目）· 自主移动机器人
> 记录周期：2026-12-06 ~ 2026-12-07
> 目标机器人：慧谷 VMX-pi（Ubuntu 22.04 / arm64 / ROS2 Humble）

本仓库用于同步备赛进度、部署经验与问题排查，方便队员快速接手。

---

## 1. 赛事要点（来自三份官方 PDF）

| 项 | 内容 |
|---|---|
| 总时长 | 225 min |
| A 管理 | 10 分（评价分，贯穿全程） |
| B 基础任务 | 30 分（68 min，10 项，0/1 计分） |
| C 导航与视觉 | 20 分（52 min，C1/C2 两轮） |
| D 综合任务 | **40 分（105 min，D1–D4 四轮）** |
| 并列判定 | 依次比 D → C → B，仍相同加赛一轮 D |

**结论：D 模块权重最高且为并列首判，是备赛优先级第一。**

- 场地：内部 4000×4000 mm（可变化不超过 30%）；通道宽 600 mm。
- 圆台：直径 400 mm，高 100/300/500 mm；点位 A300/B100/C500/D300/E100/F500。
- 工件：圆柱/矩形/半球三类，各 5 种尺寸 × 5 种颜色（红绿蓝黄紫）。
- 灯塔：黄常亮待机、绿常亮执行、到导航点绿闪 3 次、结束红常亮。
- 时间分公式：`得分 = (1 − (队伍时间 − 最快)/(最长 − 最快)) × 最高分`，仅对 600 s 内完成全部任务者计算。
- ⚠️ 三份 PDF 存在若干表述不一致（C 评分表 D 点 LED、D 结束灯常亮/闪烁、试题 P8 误植、D 二次抽签描述），**赛前需向裁判确认**。

---

## 2. 技术栈（已更正）

> 早期误判为 WPILib C++ 命令框架，F 盘完整培训资料已推翻此判断。

| 层 | 技术 |
|---|---|
| 硬件主控 | Studica VMX-pi（树莓派 CM4 载板） |
| 系统 | Ubuntu 22.04 arm64 |
| 中间件 | ROS2 Humble |
| 应用层 | Python（`application_layer`） |
| 底层驱动 | C++（`control_layer` / `vision_cpp`） |
| 导航 | Nav2 + AMCL |
| 视觉 | MNN + YOLOv5-Lite（模型 `best.mnn`，18 类） |
| 雷达 | 双 YDLIDAR（`/dev/ttyUSB0`） |
| IMU | navX |

核心工作空间：`WS49_MobileRobot`，含两个包：
- `hg_robot`：定位导航（AMCL / Cartographer / Nav2 / 双雷达 / bringup）
- `application_layer`：任务层（`Module_C`/`Module_D` 任务代码、视觉、接口封装）

⚠️ 命名差异：资料包把赛题 B 模块的 10 项基础任务命名为 `Module_C`，与赛题文件模块编号不一致。

---

## 3. 连接与部署速查

### 有线连接（推荐）
| 项 | 值 |
|---|---|
| 机器人 IP | `172.22.11.2`（始终开启） |
| PC 网卡 | 同网段静态 IP，如 `172.22.11.10/24` |
| SSH | `ssh pi@172.22.11.2`，密码 `raspberry`（root 同样可用） |
| VNC | `172.22.11.2:5901`（TightVNC :1，1280x720） |

### WiFi（AP 模式，比赛时保持）
- 热点：`VMX-1234` / `WorldSkills-1234`，密码 `password`，IP `10.12.34.2`
- 配置命令：`change_hotspot 名称 密码`

### 部署流程
```bash
# PC 侧传包
scp -r WS49_MobileRobot pi@172.22.11.2:/home/pi/

# 机器人侧
chmod +x deb_install.sh && ./deb_install.sh
colcon build --symlink-install --packages-select application_layer hg_robot
. install/setup.bash

# 启动（必须 sudo -E，否则 pigpio / Aux SPI 权限失败）
sudo -E env "PATH=$PATH" "PYTHONPATH=$PYTHONPATH" \
  "LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:$LD_LIBRARY_PATH" \
  $(which ros2) launch application_layer actuator.launch.py
```

⚠️ **关键坑**：`controller_node` 从 root 启动，pi 用户用 `ros2` CLI 查询会出现 DDS 隔离（`node list` 为空、topic echo 无数据），**必须用 root 视角验证**：
```bash
sudo -S bash -c '... source install/setup.bash; ros2 topic echo /odom --once'
```

---

## 4. 当前状态（2026-12-07 15:30）

### ✅ 已完成
- 三份赛题 PDF 阅读与赛制梳理（详见 `docs/赛事梳理.md`）
- 网线连接打通、SSH 登录、VNC 启动
- F 盘完整培训资料重读，技术栈更正为 ROS2 + Nav2 + MNN
- `WS49_MobileRobot` 上传、编译成功（application_layer + hg_robot）
- 视觉路径从 `WS48` 修正为 `WS49`
- 补齐 `libzbar.so.0` 与 `libstudica_drivers.so`（Studica 驱动 v4 float 重载补丁）
- 底层 `actuator.launch.py` 跑通：VMX HAL、pigpio、Aux SPI、navX、全部电机、视觉 `Detection_node`（`best.mnn` / 18 类 / ArUco / Action Server）全部正常
- 机器人系统时钟同步（原 2026-08-20 → 2026-12-07，与 PC 一致）
- 确认 `/odom`、TF 链（`odom→base_footprint`、`base_link→rear_laser`）在 root 视角下正常发布（各 ~6.6Hz）
- **Nav2 全栈启动成功**：`nav2_params.yaml` 注释掉遗留的错误 critic `GradientObstacle`、`navigation2.launch.py` 注释未编译的 `map_updater`；统一 root 启动后 DWB 标准 critics 全加载、所有节点 active
- 定位跨用户 DDS 隔离根因：底层 root 发 odom/tf，pi 用户 Nav2 收不到 → 全部 `ros2` 启动统一用 `sudo -E` root
- 启动脚本固化到 `/home/pi/start_actuator.sh`（重启不丢）
- 提出上位机定点操控过渡方案（详见 `docs/上位机定点操控方案.md`）

### ❌ 当前阻塞
- **雷达硬件故障（唯一硬阻塞）**：电机转但通信无有效响应——裸串口 2s 无 `A5` 帧头、`health code -1`、`baseplate info` 失败、`start scan -1`。
- 换线、重启、改波特率（230400↔115200）均无效；板上仅 1 个 CP2102（`/dev/ttyUSB0`），配置已改单雷达（禁用后雷达）。
- 后果：AMCL 无 `/scan` → `frame "map" does not exist` → 地图定位导航不可用。
- 需现场换一颗已知好雷达交叉验证。

### 📋 待办
- [ ] **P0**：现场换好雷达验证，确认雷达本体/固件故障
- [ ] **P0**：用 odom 定点先跑通定点动作（过渡方案）
- [ ] **P1**：确认上位机定点按钮接口（`d1_nav` Action / `/cmd_vel`），接入 odom 定点通道
- [ ] **P1**：固化雷达 udev 规则（当前 `/dev/lidar_front/back` 是临时软链到 `/dev/ttyUSB0`）
- [ ] **P2**：压制 `controller_node` WARN 刷屏（CPU 155%，确认不影响 odom）
- [ ] **P2**：按赛题扩展视觉类别（当前 18 类；赛题要求 5 色 × 5 尺寸）
- [ ] **P2**：向裁判确认 PDF 中若干表述不一致项
- [ ] **P3**：补编译 `map_updater`（恢复地图动态更新功能）

---

## 5. 目录说明

```
.
├── README.md                 # 本文件，总览与速查
├── docs/
│   ├── 赛事梳理.md           # 赛制、评分、场地、流程
│   ├── 技术路线与环境.md      # 技术栈更正、部署细节、关键坑
│   ├── 进度时间线.md          # 按日期汇总的工作记录
│   └── 上位机定点操控方案.md  # 绕过雷达/Nav2 的 odom 定点过渡方案
├── .workbuddy/memory/        # 原始工作日志（2026-12-06.md 等）
└── amr-deploy/               # 部署补丁包（大文件未纳入 git）
```

---

## 6. 给你的同伴：如何快速接手

1. 先看本 README 的「当前状态」和「待办」，了解卡在哪。
2. 看 `docs/赛事梳理.md` 了解赛制与优先级。
3. 接上机器人网线后，按第 3 节的 SSH/VNC 参数连接。
4. 机器人上的工作空间在 `/home/pi/WS49_MobileRobot`，源码改动前先备份。
5. 所有 `ros2` 查询请用 root 视角，避免 DDS 隔离假象（见第 3 节）。
