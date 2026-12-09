/**
  * @file    Link.c
  * @brief   双板通信对外门面的实现
  *
  * 本文件只做"转发 + 简单归约"，不含任何协议或控制逻辑：
  *   Link_Init/Service/Update      -> 转给 Channel / Gimbal 层
  *   Link_Input_*                  -> 转给 LinkGimbal_GetInput 并取单个字段
  *   Link_Link_State                -> 把分散在各层的状态汇总成一个快照
  *
  * 这样 App 层只认识 Link.h 一个头文件，将来想换掉通信实现
  * （例如改成 SPI 或 UDP）只需要替换 Link/ 目录，App 代码不受影响。
  */
#include "Link.h"

#include "LinkCan.h"
#include "LinkChannel.h"
#include "LinkGimbal.h"
#include "LinkIsr.h"
#include "LinkTime.h"
#include "RobotConfig.h"
#include "main.h"

#include <string.h>

/* ==========================================================================
 * 生命周期与周期调用
 * ========================================================================== */

bool Link_Init(void)
{
    bool ok = LinkChannel_Init();

    /* 通信没起来也把输入结构置成安全的默认值：
     * 宁可让上层读到"离线"，也不要读到一个随机的历史状态。 */
    if (!ok)
    {
        memset(&link_input, 0, sizeof(link_input));
        link_input.rearm_required = true;
    }
    return ok;
}

void Link_Service(uint32_t now)
{
    LinkChannel_Service(now);
}

void Link_Update(uint32_t now)
{
    LinkGimbal_Update(now);
}

void Link_OnCanFrameIsr(CAN_HandleTypeDef *hcan)
{
    HAL_CAN_RxFifo0MsgPendingCallback(hcan);
}

/* ==========================================================================
 * 读取控制量
 * ========================================================================== */

bool Link_Input_Read(link_input_t *out)
{
    return LinkGimbal_GetInput(out);
}

bool Link_Input_Online(void)
{
    link_input_t in;
    return LinkGimbal_GetInput(&in);
}

bool Link_Input_MotionAllowed(void)
{
    link_input_t in;
    return LinkGimbal_GetInput(&in) && in.motion_allowed;
}

bool Link_Input_FiringAllowed(void)
{
    link_input_t in;
    return LinkGimbal_GetInput(&in) && in.firing_allowed;
}

uint8_t Link_Input_AmmoMode(void)
{
    link_input_t in;
    /* 离线时 GetInput 已把 ammo_mode 清零，这里直接返回即可 */
    LinkGimbal_GetInput(&in);
    return in.ammo_mode;
}

/* ==========================================================================
 * 诊断
 * ========================================================================== */

bool Link_Link_State(uint32_t now, link_state_t *out)
{
    link_state_t s = {0};

    s.initialized = link_channel_status.initialized && !link_channel_status.config_error;
    s.output_enabled = (ROBOT_MOTOR_OUTPUT_ENABLED != 0);

    /* ---- 心跳：两块对端板子各自是否在线 ---- */
    s.chassis_peer = LinkChannel_PeerOnline(LINK_NODE_CHASSIS, now, &s.chassis_hb_age_ms);
    s.arm_peer = LinkChannel_PeerOnline(LINK_NODE_ARM, now, NULL);

    /* ---- 操控量：与 App 层看到的是同一份，保证诊断与实际行为一致 ---- */
    link_input_t in = {0};
    s.command_online = LinkGimbal_GetInput(&in);
    s.motion_allowed = in.motion_allowed;
    s.firing_allowed = in.firing_allowed;
    s.rearm_required = in.rearm_required;
    s.ammo_mode = in.ammo_mode;
    s.invalid_messages = in.invalid_messages;
    s.tx_rejected = in.tx_rejected;
    s.rx_age_ms = in.last_rx_ms ? LinkTime_AgeMs(now, in.last_rx_ms) : UINT32_MAX;

    if (out)
        *out = s;

    /* 对外含义："通信层可用，且至少一盏对端心跳是亮的" */
    return s.initialized && (s.chassis_peer || s.arm_peer);
}

bool Link_Stats(link_topic_t topic, c2c_stats_t *out)
{
    return LinkChannel_GetStats(topic, out);
}
