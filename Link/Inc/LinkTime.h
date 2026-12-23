/** @file LinkTime.h  @brief 毫秒年龄计算（兼容 uint32 回绕） */
#ifndef LINK_TIME_H
#define LINK_TIME_H

#include <limits.h>
#include <stdint.h>

/** @brief 数据年龄(ms)；updated 比 now 还新时按 0 处理 */
static inline uint32_t LinkTime_AgeMs(uint32_t now_ms, uint32_t updated_ms)
{
    uint32_t d = now_ms - updated_ms;
    return d > INT32_MAX ? 0U : d;
}

#endif
