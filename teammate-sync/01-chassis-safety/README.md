# 底盘安全层 — cmd_vel 超时自停

## 为什么需要它

厂商底盘驱动的 `twist_subscriber` 是「保持最后指令」型：收到一次 `Twist` 就持续驱动电机，**没有任何超时保护**。

这意味着任何一次「异常中断」都会变成「车带着最后的速度一直跑」：

- 控制程序崩溃
- SSH 断线
- 发布进程被 `timeout` / `kill` 杀掉
- 笔记本合盖休眠

我们真实踩过一次：测试脚本用 `timeout` 包裹发布进程，超时只杀了发布者、**没发停止指令**，车直接往前冲，最后只能强行关机。

## 架构

```
/cmd_vel  --->  [cmd_vel_watchdog]  --->  /cmd_vel_safe  --->  底盘
```

`actuator.launch.py` 把底盘的 `cmd_vel` 重映射到 `cmd_vel_safe`，因此：

- 任何发到 `/cmd_vel` 的指令都必须经过安全层
- 安全层进程不在了，底盘就收不到任何速度 → 车停
- 有人绕过安全层直接发 `/cmd_vel_safe` 也绕不过去（只有安全层在发）

## 三层保护

| 保护 | 默认值 | 行为 |
|---|---|---|
| 超时归零 | 0.4 s | 超时未收到新指令 → 下发零速 |
| 速度钳制 | 线 0.5 m/s / 角 1.0 rad/s | 越界截断，只警告一次 |
| 退出补发 | 8 帧 | 收到 SIGINT/SIGTERM 时先发零速再退出 |

NaN / inf 一律按停止处理。启动瞬间先发 3 帧零速清残留。

## 最要紧的一个坑：原来的「退出补发零速」是假的

**现象**：进程收到 `SIGTERM` 后，`finally` 里发零速，看起来代码写了，但底盘没收到。

**原因**：rclpy 默认的信号处理会先 `try_shutdown()` 关掉通信上下文。等你进 `finally` 调 `publish`，`rcl_publish` 直接返回 `CLIENT_INVALID`、**静默失败**。日志里什么都看不到。

**这跟原始事故是同一个死法**：进程一被杀，残余速度就留在底盘上。

**修法**：`rclpy.init()` 之后立刻接管信号，阻止 rclpy 提前关上下文。

```python
rclpy.init(args=args)
node = CmdVelWatchdog()

# 关键：只置标志位，不关上下文
for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, node.request_stop)

# 主循环自己轮询标志
while rclpy.ok() and not node.stop_requested:
    rclpy.spin_once(node, timeout_sec=0.05)

# 此时上下文仍然有效，零速真的发得出去
finally:
    if rclpy.ok():
        node.graceful_stop()
```

对比一下错误写法（很常见）：

```python
# ❌ 这样写零速发不出去
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    for _ in range(10):
        node.pub.publish(node.zero)   # 上下文已关，静默失败
```

## 验证

### 静态验证（不需要车动）

```bash
bash verify_watchdog2.sh
```

脚本自动跑四个阶段并统计帧数。实测结果：

| 阶段 | 帧数 | `linear.x` 实际值 |
|---|---|---|
| 空闲 | 32 | 全 `0.0` |
| 跟随 0.15 m/s | 70 | 全 `0.15` |
| 停发（>0.4 s） | 44 | 全 `0.0` |
| 再跟随 | 50 | 全 `0.15` |

**停发到归零实测 0.46 s**（0.40 s 设定 + 一个 20 Hz 周期）。

### 采样陷阱

别用 `ros2 topic echo --once` 定量。20 Hz 流下它经常因建连延迟抓空，看起来像「没输出」。要么用常驻订阅器累计帧（`probe_cmd_vel.py`），要么给足采集窗口。

### 动态验证（必须做，但需要人到场）

静态验证只能证明「指令层面会归零」，**证明不了轮子真的停**。上车前必须：

1. 把车垫起来（轮子悬空）或留出 ≥1 m 空间
2. 人站在急停旁边
3. 发速度 → 直接 `kill -TERM` 安全层 → 确认轮子立刻停

## 部署

```bash
scp cmd_vel_watchdog.py <robot>:~/lidar_bridge/
```

Launch 集成见 `actuator.launch.py`：新增 `use_cmd_vel_watchdog` 参数，默认 `true`。设为 `false` 恢复原始行为（仅排查用，真机禁止）。

> **踩坑**：launch 里 `default_value='true'` 必须带引号，`PythonExpression` 里不能出现裸 `true`（会被当 Python 标识符解析报 `name 'true' is not defined`）。

## ⚠️ 边界

这是**软件保险，不能替代硬件急停**。

- `SIGKILL`（`kill -9`）无法捕获，零速发不出去
- 断电、拔线同理
- 安全层进程本身的崩溃也只能靠底盘自身的超时兜底

所以：**真机测试必须有人在场、手能摸到急停。** 软件层的价值是覆盖「正常终止」这一类最常见的失控场景，不是覆盖全部。
