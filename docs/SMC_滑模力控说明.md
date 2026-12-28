# 滑模力控（SMC）自瞄开关说明（2026-12-28）

## 改动摘要

- 备份：`gimbal/backup/pre_smc_20261228/`（App/Library/docs/Makefile 改动前快照）
- 文件：`App/Src/Gimbal.c`、`App/Inc/Gimbal.h`；**未改通信协议**（`UART_miniPC.h` 14B 帧原样）。
- 编译：`make -j4` 通过，`build/Astra-v1.3.elf` text=75844（改前 75092）。

## 开关（默认仍为 MIT，明天可实机切换）

| 位置 | 名称 | 默认 | 说明 |
|---|---|---|---|
| 编译期宏 | `GIMBAL_AIM_SMC_MODE`（Gimbal.c 顶部） | 0 | 0=MIT 位置环（原路径，完全不变）；1=上电默认 SMC |
| 运行期变量 | `aim_smc_en`（Gimbal.h 声明） | = 宏值 | 调试器/上位机写 1 切 SMC，写 0 回 MIT（按 5ms 周期生效） |

切换只在 BACK 自瞄分支（aim_active）内生效；手动、过渡态、FRONT 都不受影响。

## SMC 控制律（每个 5ms 拍）

```
e   = θ_motor − θ_target
de  = ω_filt − θ̇_target
s   = de + λ·e
τ   = τ_ff + b·θ̇_target + J·λ·de − K·sat(s/φ)
      (τ_ff = 重力前馈表 + pitch 积分；yaw 轴 = 0)
```
- 速度反馈一阶低通：`ω_filt += 0.30·(ω_motor − ω_filt)`（抑制编码器噪声进滑模面）
- 目标角速度：对 aim 目标角差分 + 低通（0.30/拍），限幅 ±12 rad/s
- 力矩经 MIT 帧的 torq 字段下发（kp=0, kd=0；X 电机 0x1/0x2/0x3 无需换模式）
- 符号：推导后 `+J·λ·de` 正确（仿真对比过 `−` 号，明显变差）

## 参数（全部 online 可调，Gimbal.h 声明）

| 变量 | 默认 | 含义 |
|---|---|---|
| `aim_smc_lam` | 20.0 | 滑模面斜率 λ (1/s) |
| `aim_smc_K` | 6.0 | 切换增益 (N·m) |
| `aim_smc_phi` | 0.10 | 边界层厚度（防抖振） |
| `aim_smc_J` | 0.25 | yaw 惯量 kg·m²（trace 回归） |
| `aim_smc_Jp` | 0.05 | pitch 惯量 kg·m²（估计） |
| `aim_smc_b` | 5.2 | 阻尼 N·m·s/rad（trace 回归） |
| `aim_smc_fc` | 0.30 | 速度反馈低通系数/拍 |

## 离线仿真（`tools/smc_vs_mit_sim.py`、`smc_final_check.py`）

模型：J·θ̈ + b·θ̇ + Tf·tanh(θ̇/0.02) + G·sinθ = τ + d，200Hz、12bit 量化（±10N·m）、限幅 ±9.8。
yaw 的 J/b 由 trace_064400/064452 的 `state_yaw` vs `tx_yaw` 回归：J≈0.25、b≈5.2（R²≈0.73）。

| 场景 | MIT | SMC | 说明 |
|---|---|---|---|
| yaw 跟踪 trace_064400 8s（RMS） | 0.267° | **0.042°** | 真实轨迹 200Hz |
| +2 N·m 5Hz 扰动（RMS） | 0.420° | **0.059°** | 抗扰 |
| yaw 阶跃 0.05 rad 超调 | 11.7% | **0.0–2.4%** | |
| pitch 阶跃 0.02 rad（前馈误差 0.3N·m） | 0.026° | **0.009°** | 带原积分项 |
| 模型失配 J=0.15/0.4、b=3.5/8 | 0.20/0.36° | **0.085/0.12°** | 参数鲁棒 |
| 速度噪声 0.05 rad/s | — | 0.05–0.07° | 仍优于 MIT |

注意：λ 过大（≥30）在 12bit 量化下会出极限环，因此选 20。
m 输出在 `tools/smc_sim_out/`（final_compare.json、step_compare.csv、summary.json）。

## 实机注意

1. 明天先确认 `aim_smc_en=0` 与改前行为一致（MIT 路径未动），再切 `aim_smc_en=1`。
2. 先小角度/低速看是否抖振（若有，增大 phi 0.10→0.15 或降 K 6→4）；若偏慢，升 lam/K。
3. J/b 若与实车差异大（重心/配重不同），改 `aim_smc_J`/`aim_smc_b` 即可，不影响稳定性；
   等效控制项只做名义补偿，滑模项 K 覆盖误差。
4. `aim_pitch_int_*` 沿用原积分（gate 0.03、限幅 -2.2/3.5），SMC 下同样生效。
