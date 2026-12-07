#ifndef ROBOT_C2C_H
#define ROBOT_C2C_H
#include "RobotC2CConfig.h"
#include "link_c2c.h"
#define C2C_TOPIC_ENUM(name, bus, id, src, dst, short_, timeout) ROBOT_C2C_##name,

typedef enum
{
    ROBOT_C2C_CHANNEL_TABLE(C2C_TOPIC_ENUM) ROBOT_C2C_TOPIC_COUNT
} robot_c2c_topic_t;

#undef C2C_TOPIC_ENUM

typedef struct
{
    bool initialized, config_error;
    uint32_t service_ms;
} robot_c2c_status_t;

extern robot_c2c_status_t robot_c2c_status;
/** @brief 启动前检查ID冲突和总线启用状态，默认关闭时直接成功。 */
bool RobotC2C_Init(void);
/** @brief 唯一数据任务调用，自动发送心跳，其余消息由发布接口提交。 */
void RobotC2C_Service(uint32_t now);
/** @brief 通信中断转交，仅复制帧，不执行电机动作。 */
bool RobotC2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now);
/** @brief 按具名通道复制待发内容；单帧前两字节为库管理序号。 */
bool RobotC2C_Publish(robot_c2c_topic_t topic, const void *data, size_t size);
/** @brief 获取完整接收内容；online不等于运动许可。 */
bool RobotC2C_GetSnapshot(robot_c2c_topic_t topic, c2c_snapshot_t *out, uint32_t now);
bool RobotC2C_GetStats(robot_c2c_topic_t topic, c2c_stats_t *out);
/** @brief 默认输出保护：仅本节点已配置的C2C发送ID可以通过BSP。 */
bool RobotC2C_TxAllowed(uint8_t bus, uint16_t id);
#endif
