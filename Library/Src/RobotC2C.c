#include "RobotC2C.h"
#include "RobotConfig.h"
#include "RobotDevices.h"

#include "link_can.h"
#include <string.h>
robot_c2c_status_t robot_c2c_status;
#if ROBOT_C2C_ENABLED
typedef struct
{
    uint8_t bus;
    uint16_t id;
    uint8_t source, destination;
    bool short_frame;
    uint32_t timeout;
} definition_t;

#define ENTRY(name, bus, id, src, dst, short_, timeout) {bus, id, src, dst, short_, timeout},
static const definition_t definitions[] = {ROBOT_C2C_CHANNEL_TABLE(ENTRY)};
#undef ENTRY
static int indices[ROBOT_C2C_TOPIC_COUNT];
static uint32_t heartbeat_ms;
static bool heartbeat_sent;

static c2c_send_result_t send_frame(uint8_t bus, uint16_t id, const uint8_t data[8])
{
    HAL_StatusTypeDef r =
        (HAL_StatusTypeDef)link_can_send(bus, id, data);
    return r == HAL_OK ? C2C_SEND_OK : r == HAL_BUSY ? C2C_SEND_BUSY : C2C_SEND_ERROR;
}
#endif
bool RobotC2C_Init(void)
{
#if ROBOT_C2C_ENABLED
    if (robot_c2c_status.initialized)
        return !robot_c2c_status.config_error;
    c2c_route_t routes[C2C_MAX_CHANNELS];
    unsigned count = 0;
    for (unsigned i = 0; i < ROBOT_C2C_TOPIC_COUNT; i++)
    {
        const definition_t *d = &definitions[i];
        indices[i] = -1;
        bool tx = d->source == ROBOT_C2C_LOCAL_NODE;
        if (!tx && d->destination != 0 && d->destination != ROBOT_C2C_LOCAL_NODE)
            continue;
        if (count >= C2C_MAX_CHANNELS || d->bus < 1 || d->bus > 2 ||
            (d->bus == 1 ? !ROBOT_ENABLE_CAN1 : !ROBOT_ENABLE_CAN2))
            goto fail;
        indices[i] = (int)count;
        routes[count++] = (c2c_route_t){d->bus, d->id, tx, d->short_frame, d->timeout};
    }
    if (!C2C_Init(routes, count, send_frame))
        goto fail;
    robot_c2c_status.initialized = true;
    return true;
fail:
    robot_c2c_status.config_error = true;
    robot_c2c_status.initialized = true;
    return false;
#else
    return true;
#endif
}

void RobotC2C_Service(uint32_t now)
{
#if ROBOT_C2C_ENABLED
    if (!robot_c2c_status.initialized || robot_c2c_status.config_error)
        return;
    robot_c2c_status.service_ms = now;
    if (!heartbeat_sent || (uint32_t)(now - heartbeat_ms) >= ROBOT_C2C_HEARTBEAT_MS)
    {
        uint8_t data[8] = {0, 0, 1, ROBOT_C2C_LOCAL_NODE};
        for (unsigned i = 0; i < 4; i++)
            data[4 + i] = (uint8_t)(now >> (8 * i));
        robot_c2c_topic_t topic = (robot_c2c_topic_t)(ROBOT_C2C_LOCAL_NODE - 1);
        if (RobotC2C_Publish(topic, data, 8))
        {
            heartbeat_ms = now;
            heartbeat_sent = true;
        }
    }
    C2C_Service(now);
#else
    (void)now;
#endif
}

bool RobotC2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now)
{
#if ROBOT_C2C_ENABLED
    return robot_c2c_status.initialized && !robot_c2c_status.config_error &&
        C2C_OnCanFrame(bus, id, data, size, now);
#else
    (void)bus;
    (void)id;
    (void)data;
    (void)size;
    (void)now;
    return false;
#endif
}

bool RobotC2C_Publish(robot_c2c_topic_t topic, const void *data, size_t size)
{
#if ROBOT_C2C_ENABLED
    return robot_c2c_status.initialized && !robot_c2c_status.config_error &&
        (unsigned)topic < ROBOT_C2C_TOPIC_COUNT && indices[topic] >= 0 &&
        C2C_Publish((unsigned)indices[topic], data, size);
#else
    (void)topic;
    (void)data;
    (void)size;
    return false;
#endif
}

bool RobotC2C_GetSnapshot(robot_c2c_topic_t topic, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
#if ROBOT_C2C_ENABLED
    return robot_c2c_status.initialized && !robot_c2c_status.config_error &&
        (unsigned)topic < ROBOT_C2C_TOPIC_COUNT && indices[topic] >= 0 &&
        C2C_GetSnapshot((unsigned)indices[topic], out, now);
#else
    (void)topic;
    (void)now;
    return false;
#endif
}

bool RobotC2C_GetStats(robot_c2c_topic_t topic, c2c_stats_t *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
#if ROBOT_C2C_ENABLED
    return robot_c2c_status.initialized && !robot_c2c_status.config_error &&
        (unsigned)topic < ROBOT_C2C_TOPIC_COUNT && indices[topic] >= 0 &&
        C2C_GetStats((unsigned)indices[topic], out);
#else
    (void)topic;
    return false;
#endif
}

/** @brief 将默认不动电机落实到实际CAN出口，不依赖任务恰好没调用驱动。 */
bool RobotC2C_TxAllowed(uint8_t bus, uint16_t id)
{
#if ROBOT_MOTOR_OUTPUT_ENABLED
    (void)bus;
    (void)id;
    return true;
#elif ROBOT_C2C_ENABLED
    if (!robot_c2c_status.initialized || robot_c2c_status.config_error)
        return false;
    for (unsigned i = 0; i < ROBOT_C2C_TOPIC_COUNT; i++)
        if (definitions[i].source == ROBOT_C2C_LOCAL_NODE && definitions[i].bus == bus &&
            definitions[i].id == id)
            return true;
    return false;
#else
    (void)bus;
    (void)id;
    return false;
#endif
}
