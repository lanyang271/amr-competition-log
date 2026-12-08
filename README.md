# 自主移动机器人竞赛备赛工作记录

> 第四届全国技能大赛上海市选拔赛（世赛选拔项目）· 自主移动机器人
> 记录周期：2026-12-06 ~ 2026-12-08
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

### 🆕 2026-12-08 当日进展（详见 `docs/2026-12-08工作总结报告.md`）

- **找到"车不动"的第一层根因**：终端 `python3` 指向 miniconda Python 3.8，而 ROS rclpy 只装在系统 3.10 →
  所有 `python3 /home/pi/xxx.py` 一执行就报 `ModuleNotFoundError: rclpy._rclpy_pybind11`，**指令根本没发出去**。
  修复：新增 `step.sh` 包装器强制 `/usr/bin/python3` + 对齐 DDS，修复后车真的前进。
- **定位第二层根因：驱动板通道串扰**。底盘板（CAN 42）通道 0~3 为四轮，机械臂板（CAN 52）通道 0/1 为转盘/升降；
  底层按 6 连续通道下发，机械臂板把多出来的两路当成自己的通道 0/1 执行 →
  于是"给轮子通电，升降器降到底""前进时转盘左转"。**建议断开机械臂板 CAN 线，四轮即可正常驱动。**
- 实测数据：四轮占空比 50%、3 秒前进 **75 cm**（约 25 cm/s）；四轮直写转速通道完全无效，已弃用。
- 新增运动工具链：`step.sh`/`step.py`（单步与连续动作）、`calib_wizard.py`（标定向导）、
  `run_task.py`/`run_task.sh`（正式演示：按 Enter 开始、自动亮红灯）、`routes.json`（路线预设）、`wheel_map.py`（逐轮诊断）。
- 新增文档：`docs/今日问题总结.md`、`docs/导航失败分析.md`、`docs/开环运动方案.md`、`docs/赛场步骤清单.md`。
- 当前最大阻塞变为**电机驱动间歇性不执行 + 通道串扰**（硬件侧）。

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
- **电机驱动间歇性执行 + 通道串扰（2026-12-08 新增，最高优先级）**：同一指令有时四轮动、有时完全不动、
  有时升降器降到底。已排除软件（环境、配置、多实例、动作服务器均已验证），需断开机械臂板 CAN 或检查 CAN 线。
- **雷达硬件故障**：电机转但通信无有效响应——裸串口 2s 无 `A5` 帧头、`health code -1`、`baseplate info` 失败、`start scan -1`。
- 换线、重启、改波特率（230400↔115200）均无效；板上仅 1 个 CP2102（`/dev/ttyUSB0`），配置已改单雷达（禁用后雷达）。
- 后果：AMCL 无 `/scan` → `frame "map" does not exist` → 地图定位导航不可用。
- 需现场换一颗已知好雷达交叉验证。

### 📋 待办
- [ ] **P0**：断开机械臂板（CAN 52）后重测四轮前进，确认轮子能走且升降/转盘不动
- [ ] **P0**：重新标定前进速度与转向角度（`step.sh calib fwd` / `step.sh calib turn`）
- [ ] **P0**：拼装完整路线并实跑（`run_task.sh` + `routes.json`）
- [ ] **P1**：现场换好雷达验证，确认雷达本体/固件故障
- [ ] **P1**：用 odom 定点先跑通定点动作（过渡方案）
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
│   ├── 2026-12-08工作总结报告.md  # ★ 当日完整总结（问题、数据、产出、待办）
│   ├── 今日问题总结.md        # 问题时间线 + 正确排查顺序 + 踩坑表
│   ├── 导航失败分析.md        # 导航失效的分层原因与硬件清单
│   ├── 开环运动方案.md        # 不用导航的开环运动方案
│   ├── 底盘运动通道最终方案.md # /chassis_ctrl 通道定案
│   ├── 赛场步骤清单.md        # 入场到评分演示的完整流程
│   ├── 技术路线与环境.md      # 技术栈更正、部署细节、关键坑
│   ├── 进度时间线.md          # 按日期汇总的工作记录
│   └── 上位机定点操控方案.md  # 绕过雷达/Nav2 的 odom 定点过渡方案
├── scripts/                  # 运动、标定、演示、诊断脚本（见下节）
├── .workbuddy/memory/        # 原始工作日志（2026-12-06.md 等）
└── amr-deploy/               # 部署补丁包（大文件未纳入 git）
```

### scripts/ 速查

| 脚本 | 用途 |
|---|---|
| `step.sh` / `step.py` | 主要运动工具：`fwd 50` / `turn 90` / `time 2` / `seq "..."` / `stop` / `check` |
| `calib_wizard.py` | 标定向导：`step.sh calib fwd` 走一段后输入实测值 |
| `run_task.py` / `run_task.sh` | 正式演示：独立运行、按 Enter 开始、按 `routes.json` 走路、自动红灯 |
| `routes.json` | 路线预设（支持场地坐标自动拆成转向+直行） |
| `wheel_map.py` | 逐个轮子通电，诊断通道与电机对应 |
| `drive.py` | `/chassis_ctrl` 通道运动脚本（备查） |
| `kill_robot.sh` | 急停：杀掉控制进程 |

> ⚠️ 板上必须用 `step.sh` 而不是 `python3 step.py`，否则会跑到 conda 3.8 上报 rclpy 缺失。

---

## 6. 给你的同伴：如何快速接手

1. 先看本 README 的「当前状态」和「待办」，了解卡在哪。
2. 看 `docs/赛事梳理.md` 了解赛制与优先级。
3. 接上机器人网线后，按第 3 节的 SSH/VNC 参数连接。
4. 机器人上的工作空间在 `/home/pi/WS49_MobileRobot`，源码改动前先备份。
5. 所有 `ros2` 查询请用 root 视角，避免 DDS 隔离假象（见第 3 节）。
