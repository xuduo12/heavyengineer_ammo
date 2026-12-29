# Astra-v1.3 云台板固件（STM32F407IGHx + FreeRTOS）

> 队伍：ASTRA（RMUL 2026） · 硬件：云台控制板（C 板） · 芯片：STM32F407IGHx · 版本：V1.3
> 最后更新：2026-12-30 · 仓库：`https://github.com/xuduo12/heavyengineer_ammo`（分支 `main`）

本仓库是**云台控制板固件**：3 个达妙电机云台（pitch 主轴 0x1 / pitch 从轴 0x2 / yaw 0x3）+ 6 路摩擦轮 + 1 路拨盘的速度/位置闭环、**自瞄位置直控（MIT 位置环，可切 SMC 滑模力控）**、**发射机构单发门控与掉速计数**、**与自瞄上位机的 USART1 绝对角协议**、**与底盘板的 CAN 双板通信（Link 层）**。配套视觉代码在独立仓库（不公开源码，仅发布文档/测试日志/视频/历史记录）。

---

## 1. 当前功能状态（2026-12-30）

| 模块 | 状态 | 说明 |
|---|---|---|
| 云台控制 `Gimbal.c` | 已实车使用 | BACK 档自瞄（位置直控 + 重力前馈 LUT + pitch 门限积分），FRONT 前向，ZERO 停机，FRONT/BACK 过渡 |
| 自瞄接管 | 已实车使用 | 上位机识别到装甲板（flags bit3=1 且 300ms 在线）后平滑切入；丢目标 200ms 后回手动 |
| 发射控制 `Ammo.c` | 已实车使用 | 摩擦轮闭环、fire 上升沿单发、冷却、刹车、掉速计数（实测 rpm 掉幅 100~250，阈值 60） |
| 串口协议 `UART_miniPC` | 已实车使用 | USART1 115200 8N1，14B 帧，上下行 200Hz，看门狗 300ms |
| 双板 CAN 通信 `Link/` | 可用 / 默认不依赖 | CAN2 0x500~0x511，32 字节操控/反馈帧；链路在线（且输出使能）时才参与运动许可 |
| 重力前馈标定 | 已实车使用 | 自动慢斜坡标定：有头表 `pitch_grav_tab`（有摩擦轮反馈）与无头表 `pitch_grav_tab_nofb` |
| 姿态 `INS.c` | 已实车使用 | BMI088 + VQF 六轴姿态，写入 `data_ins` |
| SMC 滑模力控 | 可切换（默认关） | 离线仿真验证（yaw 跟踪 RMS 0.27°→0.04° 级），`aim_smc_en` 在线切换 |

> ⚠️ **注意 `ROBOT_MOTOR_OUTPUT_ENABLED` 的实际作用范围**：仓库值为 `0`，但它**只**影响 `Link.c` 的 `output_enabled` 状态位与 `LinkGimbal.c` 反馈帧的 `fault` 位（置 `LINK_FAULT_LINK`）；**不会拦截电机 CAN 帧**，`Gimbal.c` / `Ammo.c` 仍按逻辑驱动电机。要真正关断电机，请用遥控器切 ZERO 档/断电，或在 `canx_send_data` / 任务入口自加守卫（改后需重验并烧录）。

---

## 2. 仓库目录结构（2026-12-30 整理后）

```
gimbal/
├── README.md                 本文件（总览）
├── 使用须知.txt              上手必读（CAN 中断、电机结构体、板间通信约定）
├── 版本更新.txt              变更记录（V1.0~V1.3）
├── Makefile / .ioc / .ld     构建与 CubeMX 工程
├── App/                      任务与业务逻辑（本队自研）
│   ├── Gimbal.c/.h           云台控制与自瞄（状态机 / MIT / SMC / 重力 LUT / 标定 / 积分）
│   ├── Ammo.c/.h             发射控制（摩擦轮速度环 / 拨盘单发门控 / 掉速计数 / 逐发补偿）
│   ├── Data.c                数据任务（200Hz：裁判系统 / 上位机 / 遥控器 / Link 维护 / 内存监控）
│   ├── INS.c/.h              姿态任务（5ms：BMI088 + VQF）
│   └── Chassis.c/.h          占位（底盘任务在底盘板）
├── Link/                     双板通信唯一实现（ISR 入队 → 任务组包/CRC → 发送）
│   ├── LinkConfig.h          唯一配置入口（总线/节点号/CAN ID/时间常量）
│   ├── LinkTransport.c/.h    分片/组包/CRC16/收发队列
│   ├── LinkChannel.c/.h      通道表 + 心跳（0x500/0x501/0x502）
│   ├── LinkProtocol.c/.h     32 字节操控帧 0x510 / 反馈帧 0x511 编解码
│   ├── LinkGimbal.c/.h       时效、联锁、鼠标差分、反馈采集
│   └── Link.c/.h             对外门面（Link_Init / Link_Service / Link_Update / Link_Input_*）
├── Library/                  驱动与算法
│   ├── UART_miniPC.c/.h      上位机串口协议（14B 帧、DMA 双缓冲、200Hz 状态帧）
│   ├── CAN_receive.c         CAN 接收中断（电机反馈分发 + Link_RxIsr + 摩擦轮反馈时间戳）
│   ├── motor.c/.h            达妙/DJ 电机编解码、转速滤波、掉速峰值
│   ├── PID.c / VQF_filter.c / MahonyAHRS.c / ADRC.c / alg_filter.c
│   ├── referee.c / remote_control.c / VT13_rc_ctrl.c / dm_imu.c / BMI088.c …
│   └── c2c.c                 遗留全局量定义（data_g2c_* / data_c2g_*）
├── Core/                     CubeMX 外设初始化、中断向量、FreeRTOS 任务表
├── Bsp/                      串口头文件与 CAN 发送辅助（保持原样）
├── Drivers/ Middlewares/     STM32 HAL / CMSIS / FreeRTOS（厂商代码，不改）
├── docs/                     设计与调参文档（见下）
├── tools/autosync.py         本机 ↔ GitHub 自动同步脚本（开发工具）
└── archive/                  【本地保留、不推送】历史备份、外校参考、调试脚本、trace（已 .gitignore）
```

**不进入 GitHub 的内容**（已写入 `.gitignore`，本地归档于 `archive/`）：`archive/backup/`（改前源码/elf/Flash 快照）、`archive/ref_sp25/` 与 `archive/sp25_port/`（同济 sp_vision_25 参考与移植笔记，属外校代码）、`archive/tools/`（调试脚本、trace 采样、SMC 仿真输出）、`.workbuddy/`（本地工作日志/调试脚本/运行 trace）、`build/`、`*.log *.jsonl *.bak*`。

---

## 3. 文档索引

| 文档 | 内容 |
|---|---|
| [docs/架构说明.md](docs/架构说明.md) | 分层结构、任务与周期、上电启动顺序、Link 层调用链、"想改 X 动哪个文件" |
| [docs/双板通信协议.md](docs/双板通信协议.md) | CAN 双板通信：ID 分区、单帧/分片格式、CRC16、32 字节字段偏移、时效联锁 |
| [docs/云台控制.md](docs/云台控制.md) | 模式状态机、自瞄链路、重力前馈双表与自动标定、pitch 积分门限与死区、滑模力控、限位与安全 |
| [docs/发射控制.md](docs/发射控制.md) | 摩擦轮速度闭环、拨盘单发门控时序、掉速计数、刹车、逐发补偿、在线可调参数表、调参记录 |
| [docs/上位机串口协议.md](docs/上位机串口协议.md) | USART1 帧格式、目标帧/状态帧字段、看门狗、与视觉端约定 |
| [docs/开发与烧录.md](docs/开发与烧录.md) | 工具链、编译、CMSIS-DAP/OpenOCD 烧录与 1MB Flash 备份、改前快照规范、常见坑 |
| [docs/测试与调参记录.md](docs/测试与调参记录.md) | 2026-12-27~30 实车调参记录、参数变更历史、证据与恢复方法 |
| [docs/SMC_滑模力控说明.md](docs/SMC_滑模力控说明.md) | 滑模力控推导、离线仿真对比、在线切换 |
| [使用须知.txt](使用须知.txt) / [版本更新.txt](版本更新.txt) | 原始上手说明与版本变更 |

---

## 4. 快速开始

```bash
# 工具链：arm-none-eabi-gcc（本机 /f/astra/10 2021.10）+ mingw32-make，仓库根目录执行
make -j8                 # 产物 build/Astra-v1.3.{elf,bin,hex,map}
make clean

# 改单个 .c 后若编译异常，先删对应目标文件再全量（避免并行时间戳跳编）
rm -f build/Gimbal.o && make -j8
```

烧录（CMSIS-DAP + OpenOCD，详见 docs/开发与烧录.md）：

```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "init; dump_image archive/backup/cboard_flash_before.bin 0x08000000 0x100000; \
      program build/Astra-v1.3.elf verify reset exit"
```

**每次改固件前**按 `docs/开发与烧录.md` 第 4 节留存 `archive/backup/<时间戳>_<标签>/`（改前源码、改前 elf、烧前 1MB Flash dump）。

---

## 5. 安全边界（务必遵守）

| 项 | 机制 | 位置 |
|---|---|---|
| 输出状态位（非拦截） | `ROBOT_MOTOR_OUTPUT_ENABLED`（当前 0）：仅置 Link `output_enabled=false` 与反馈帧 `fault=LINK_FAULT_LINK`；**不拦电机 CAN 帧**（见第 9 节第 5 条） | `Library/Inc/RobotConfig.h`、`Link.c:97`、`LinkGimbal.c:105` |
| 机械软限位 | pitch ∈ [0.8019, 1.34718] rad；yaw ∈ [-0.74865, 1.0523] rad（自瞄/手动目标与积分回写钳位） | `Gimbal.c` |
| 力矩限幅 | MIT 力矩 ±9.8 Nm（达妙编码 ±10 Nm 留余量）；pitch 积分限 [-2.2, +4.0] Nm | `Gimbal.c` |
| 自瞄在线看门狗 | 上位机目标帧 300ms 未到 → 离线（不回绝对角、不回 fire） | `UART_miniPC.c` |
| 切入/退出平滑 | 切自瞄 250ms smoothstep 渐变；丢目标 200ms 防抖后回手动基准（以当前角为零点） | `Gimbal.c` |
| fire 单发 | 只认上升沿；冷却 `trig_shot_hold_ms=300ms`、刹车期、空转 4000ms 内的上升沿被吞（不会补发） | `Ammo.c` |
| 推弹兜底 | 掉速确认后 0.70 齿收尾；无掉速 1.25 齿强制收尾；最长推 1200ms 超时收尾 | `Ammo.c` |
| 重力补偿门控 | 摩擦轮反馈离线 → 自动切无头表 `pitch_grav_tab_nofb`；表外取端点值不外推 | `Gimbal.c` |

---

## 6. 关键可调参数（RAM 在线可改，调试器直接写）

完整列表与含义见 [docs/云台控制.md](docs/云台控制.md) 与 [docs/发射控制.md](docs/发射控制.md)。以下为 2026-12-30 实车生效值：

**云台（App/Src/Gimbal.c，GIMBAL_USE_AIM=1）**

| 变量 | 值 | 含义 |
|---|---|---|
| `aim_pitch_kp / kd` | 500 / 2.8 | pitch MIT 位置环（kp=500 已是达妙上限） |
| `aim_yaw_kp / kd` | 270 / 2.0 | yaw MIT 位置环 |
| `aim_pitch_int_ki` | 50 | pitch 门限积分增益 Nm/(rad·s) |
| `aim_pitch_int_min / max` | -2.2 / 4.0 | pitch 积分力矩限幅 Nm |
| `aim_pitch_int_gate` | 0.03 | 积分门限 rad（≈1.72°） |
| `aim_pitch_int_idb` | 0.0001 | 积分保持死区 rad（≈0.0057°；04:50 由 0.005 改小，允许门限积分消静差） |
| `pitch_grav_tab[9]` | 9 点，0.82~1.30 rad | 有摩擦轮反馈时的重力前馈表（Nm） |
| `pitch_grav_tab_nofb[9]` | 9 点，0.82~1.30 rad | 无摩擦轮反馈时的重力前馈表（Nm） |
| `aim_smc_lam/K/phi/J/Jp/b/fc` | 20 / 6 / 0.10 / 0.25 / 0.05 / 5.2 / 0.30 | SMC 参数（`aim_smc_en` 默认 0） |
| `F2B_RATE / B2F_RATE` | 0.35 / 0.5 rad/s | 前/后向切换目标角斜坡速度 |

**发射（App/Src/Ammo.c）**

| 变量 | 值 | 含义 |
|---|---|---|
| `trig_shot_hold_ms` | 300 | 收尾后冷却（2026-12-29 由 1500 改来） |
| `trig_shot_max_push_ms` | 1200 | 单发最长推弹时间 |
| `trig_stop_tooth` | 0.70 | 掉速确认后推程比例收尾 |
| `trig_fire_push_rpm` | -1500 | 推弹目标转速 rpm（负=拨弹方向） |
| `trig_pos_kp / ki / kd` | 4500 / 9000 / 80 | 拨盘位置环增益 |
| `trig_out_lo / hi` | -16000 / 3000 | 电流限幅 |
| `trig_brake_kd / ms / rpm / imax` | 6 / 200 / 80 / 7000 | 收尾主动刹车 |
| `ammo_dip_trig_rpm / rearm_rpm` | 60 / 25 | 掉速计发阈值 / 重新武装阈值 |
| `ammo_min_interval_ms` | 650 | 计发最小间隔 |
| `WHEEL_SPINUP_MS` | 4000 | 进发射档后摩擦轮空转（ms） |
| 摩擦轮目标转速 | 一级 4074.6 / 二级 4274.6 rpm | 6 轮独立转向宏 |

**全局开关**：`ROBOT_MOTOR_OUTPUT_ENABLED`（仅 Link 状态位/故障位，不拦电机帧）、`GIMBAL_AIM_SMC_MODE`（0=MIT，1=SMC）、`GIMBAL_USE_AIM`（1=启用自瞄）、`GIMBAL_RC_SOURCE`（0=VT13，1=DT7）。

---

## 7. 通信接口一览

| 接口 | 物理 | 协议 | 对端 | 文档 |
|---|---|---|---|---|
| 自瞄上位机 | USART1（PB7 RX / PA9 TX，115200 8N1） | 14B 帧 `AA 55 CMD SEQ LEN=8 DATA FF`，角度 int16·1e-4 rad | 视觉（上位机） | docs/上位机串口协议.md、Library/Inc/UART_miniPC.h |
| 底盘板 | CAN2（1 Mbps） | 0x500~0x511：心跳 8B、操控/反馈 32B 分片 + CCITT-FALSE CRC16 | 底盘板（节点 1） | docs/双板通信协议.md |
| 云台电机 | CAN2 | 达妙 MIT 帧：0x11/0x12/0x13 反馈，0x1/0x2/0x3 控制 | DM 电机 ×3 | App/Src/Gimbal.c、Library/Inc/motor.h |
| 摩擦轮/拨盘 | CAN1（摩擦轮）/ CAN2（拨盘） | DJ 标准电流帧 0x200（4 槽）、0x1FF（3 槽）；反馈 0x201~0x207 | 无刷电机 ×7 | App/Src/Ammo.c、Library/Src/CAN_receive.c |
| 遥控器 | DBUS（USART3）/ VT13（图传） | `GIMBAL_RC_SOURCE` 选择，默认 DT7 `data_rc` | 遥控器 | Library/Src/remote_control.c |
| 裁判系统 | USART6 | 0xA5 帧解析 | 裁判系统串口 | Library/Src/referee.c |

---

## 8. 版本与恢复

- 版本：固件 V1.3（2026-12-10 双板通信合并为 Link 层）→ 2026-12-28~30 实车调参（见 `版本更新.txt`、`docs/测试与调参记录.md`）。
- 旧版本留存方式：
  1. 本机 `archive/backup/<时间戳>_<标签>/`：每次改动前的源码、elf、Flash dump（`Gimbal.c.before`、`Astra-v1.3.elf.before`、`cboard_flash_before.bin`）。
  2. 本机整仓快照（含整理前 `.git`）：`F:/astra/code/6/gimbal_backup_20261230_0615/`，以及 `git_history_all.bundle`（`git clone <bundle>` 可还原全部旧历史）。
  3. 回退代码：`git checkout <commit> -- App/Src/Gimbal.c`；回退固件：重烧 `archive/backup/<时间戳>_<标签>/Astra-v1.3.elf.before` 或 Flash dump。
- 恢复实车定版参数（2026-12-30 04:55 后烧录）：`App/Src/Gimbal.c` 中 `aim_yaw_kp=270, aim_yaw_kd=2.0, aim_pitch_int_max=4.0, aim_pitch_int_idb=0.0001`，`Ammo.c` 中 `trig_shot_hold_ms=300`。

---

## 9. 已知限制与注意事项

1. **不要在本机 `main` 里提交 `build/`、`.workbuddy/`、trace、日志**：`.gitignore` 已屏蔽；2026-12-30 前曾误推 `.workbuddy` 调试脚本（含主机连接信息），已在 2026-12-30 整理时从 git 历史彻底清除，并备份旧历史于本机 `gimbal_backup_20261230_0615/`。
2. **pitch kp=500 已到 DM 协议上限**，静差只能靠重力前馈 + 积分（`aim_pitch_int_idb`）解决；`idb` 改小后积分在平衡点附近可能来回充放，需实车观察 `aim_pitch_int_out`。
3. **重力表**：有头/无头表独立，摩擦轮 CAN 反馈离线 100ms 自动切无头表；表节点固定 0.82~1.30 rad（9 点，0.06 rad），改动行程时需同步 `GRAV_TAB_X0/DX` 并重新标定。
4. **fire 门控在视觉侧**（逐板判准）；固件只做上升沿单发与冷却，冷却/刹车/空转期间的上升沿会被**吞掉不补发**。
5. **`ROBOT_MOTOR_OUTPUT_ENABLED` 名不副实（重要）**：`RobotConfig.h` 原注释称「设为 0 时拦下所有电机 CAN 帧」，但实际代码里该宏只出现在 `Link.c:97`（`output_enabled`）与 `LinkGimbal.c:105`（`fault` 位），`Gimbal.c` / `Ammo.c` / `motor.c` / `bsp_can.c` 均未引用，App 层也未消费 Link 输入；因此**设为 0 时电机仍会按 Gimbal/Ammo 逻辑出力**。2026-12-30 整理时只把注释改为如实描述，未改代码（以保持固件二进制逐字节一致）；如需真正硬保护，请在 `canx_send_data` 或 `Gimbal_Task`/`Ammo_Task` 入口加 `#if ROBOT_MOTOR_OUTPUT_ENABLED` 守卫，并重新验证烧录。
6. `build/` 产物不入库；以源码为准。

---

## 10. 许可与致谢

- 本仓库固件源码版权归队伍所有；厂商代码（ST HAL / CMSIS / FreeRTOS）保留原许可。
- 参考过外校开源项目（同济 `sp_vision_25`、南理 `rmcs_auto_aim_v2` 等），其源码仅存于本机 `archive/`，**未包含在本仓库**。
- 本地调试脚本中的主机信息已于 2026-12-30 从仓库与历史移除，仅保留在本机 `archive/tools/`。
