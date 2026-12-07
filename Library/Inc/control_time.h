#ifndef CONTROL_TIME_H
#define CONTROL_TIME_H

#include <stdint.h>
#include <limits.h>

/**
 * @brief 计算控制数据年龄，兼容毫秒回绕和读取期间到达的新帧。
 * @param now_ms 本轮开始时记录的毫秒时间。
 * @param updated_ms 同一毫秒时基中的数据更新时间。
 * @retval 年龄，单位ms；新帧比本轮时间稍新时按0处理。
 * @note 两时间的实际间距须小于2^31ms；未收帧须由调用方单独判断。
 */
static inline uint32_t ControlTime_AgeMs(uint32_t now_ms, uint32_t updated_ms)
{
    uint32_t elapsed = now_ms - updated_ms;
    return elapsed > INT32_MAX ? 0U : elapsed;
}

#endif
