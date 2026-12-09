/**
  * @file    LinkTime.h
  * @brief   通信层时间工具：毫秒年龄计算，兼容回绕
  */
#ifndef LINK_TIME_H
#define LINK_TIME_H

#include <limits.h>
#include <stdint.h>

/**
  * @brief 计算"数据有多旧"，兼容 uint32 毫秒计数回绕
  * @param now_ms     本轮开始时记录的毫秒时间
  * @param updated_ms 同一时基中的数据更新时刻
  * @retval 年龄，单位 ms；若 updated_ms 比 now_ms 还新（读到本周期之后到达的帧），按 0 处理
  * @note   两个时刻的真实间距必须小于 2^31 ms（约 24.8 天），本工程完全满足。
  *         调用方若不确定"是否收到过"，必须自己先判断 received 标志。
  */
static inline uint32_t LinkTime_AgeMs(uint32_t now_ms, uint32_t updated_ms)
{
    uint32_t elapsed = now_ms - updated_ms;
    return elapsed > INT32_MAX ? 0U : elapsed;
}

#endif
