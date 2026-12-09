# Astra 云台板固件

STM32F407IGHx + FreeRTOS 的云台/发射控制固件，通过 CAN 与底盘板组成双板系统。

## 快速开始

```bash
# 需要 arm-none-eabi-gcc 与 make（Windows 下 mingw32-make 亦可）
make -j8            # 产物在 build/Astra-v1.3.{elf,hex,bin}
make clean
```

上电前请先确认 `Library/Inc/RobotConfig.h` 里的 `ROBOT_MOTOR_OUTPUT_ENABLED`
（默认 0，表示电机不出力，只验证反馈与通信）。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/架构说明.md](docs/架构说明.md) | 目录划分、每个文件干什么、任务时序、"想改 X 该动哪个文件" |
| [docs/双板通信协议.md](docs/双板通信协议.md) | CAN 线路格式、分片/CRC、字节偏移表、时效与安全联锁 |
| [使用须知.txt](使用须知.txt) | 上手注意事项 |
| [版本更新.txt](版本更新.txt) | 变更记录 |

## 目录

```
Core/        CubeMX 外设初始化与中断向量
Link/        双板通信（唯一实现，App 层只包含 Link.h）
App/         云台 Gimbal、发射 Ammo、姿态 INS、数据采集 Data
Library/     电机/IMU/遥控器/裁判系统驱动与 PID/VQF/滤波算法
Drivers/     STM32 HAL（厂商代码）
Middlewares/ FreeRTOS（厂商代码）
```
