# tests/ —— Link 传输层的主机端测试

这两个测试**直接编译 `Link/Src/LinkTransport.c` 和 `Link/Src/LinkProtocol.c` 的原文件**
（不复制、不改动），只用一个极小的 shim（本目录的 `main.h` / `cmsis_os.h` /
`RobotConfig.h`）替掉 MCU 专有的 `HAL_GetTick()` 与 PRIMASK 操作。
好处是测的就是上车的同一份代码。

需要主机上的 gcc（MinGW / Linux / macOS 均可，**不能用 arm-none-eabi-gcc**）。

## 运行

在 `tests/` 目录下：

```bash
gcc -std=c11 -Wall -O1 -I. -I../Link/Inc \
    test_link.c ../Link/Src/LinkTransport.c ../Link/Src/LinkProtocol.c \
    -o test_link -lm
./test_link

gcc -std=c11 -Wall -O1 -I. -I../Link/Inc \
    test_resync.c ../Link/Src/LinkTransport.c ../Link/Src/LinkProtocol.c \
    -o test_resync -lm
./test_resync
```

Windows 下把 `gcc` 换成 `F:\astra\mingw\bin\gcc.exe`，运行换成 `.\test_link.exe`。

## test_link.c 覆盖什么

| # | 用例 | 验证点 |
|---|---|---|
| 1 | 32 字节报文分片 | 正好 9 帧；受 `LINK_TX_FRAMES_PER_SERVICE` 预算约束（5 片/轮 → 2 个周期发完） |
| 2 | 真实反馈帧往返 | 编码 → 分片 → 重组 → 解码，所有浮点逐位相同 |
| 3 | 分片被篡改 | CRC 拦住，不提交快照，`rx_crc_errors` 递增 |
| 4 | 重复报文重放 | 不刷新 `received_ms`（防重放），`rx_duplicates` 递增 |
| 5 | 对端重启 | 序号归 0 后仍能被接受 |
| 6 | 分片乱序到达 | 依靠位图仍能正确重组 |
| 7 | 分片缺失 | 不判在线，组包超时后 `rx_expired` 递增 |

## test_resync.c 覆盖什么

专门测 `accept()` 里的"对端重启"规则（这是评审发现的 bug 的回归测试）：

- 先用序号 **5000** 建立基线；
- 模拟对端重启：序号回到 **0**，且静默超过 `LINK_RESYNC_MS` → **必须接受**；
- 对照组 1：窗口**内**收到倒退序号（60000）→ **必须拒绝**并计 `rx_duplicates`；
- 对照组 2：窗口**内**收到完全相同的序号 → **必须拒绝**。

> 这个测试在旧实现上是失败的（重启后的 seq 0 被判成重复帧，链路会卡住
> 好几分钟）。改 `accept()` 之前请先跑一遍确认它还通过。
