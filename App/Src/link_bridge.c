#include "link_bridge.h"
#include "GimbalLink.h"
#include "GimbalLinkProtocol.h"
#include "RobotC2C.h"
#include "RobotConfig.h"
#include "RobotDevices.h"
#include "INS.h"
#include "motor.h"
#include "cmsis_os.h"

extern link_ctrl_t link_ctrl;

extern data_motor_t data_motor;

/** @brief IMU 是否已产出有效姿态：未初始化时 q 全 0。 */
static uint8_t imu_ready(void)
{
    float qn = data_ins.q[0] * data_ins.q[0] + data_ins.q[1] * data_ins.q[1] +
               data_ins.q[2] * data_ins.q[2] + data_ins.q[3] * data_ins.q[3];
    return (uint8_t)(qn > 0.5f);
}

/**
  * @brief 初始化板间通信。
  * @retval true 表示通道表初始化成功。
  * @note  必须在 can_filter_init() 之后调用：先让CAN进LISTENING且FIFO中断
  *        打开，才能收到对端帧；否则初始化期间会丢帧。
  */
bool LinkBridge_Init(void)
{
    if (!RobotC2C_Init())
        return false;

    link_ctrl.online = false;
    link_ctrl.motion_allowed = false;
    link_ctrl.firing_allowed = false;
    link_ctrl.ammo_mode = 0;
    link_ctrl.rearm_required = true;
    return true;
}

/**
  * @brief 通信服务：维护 RobotC2C 收发队列与心跳。
  * @param now HAL_GetTick()
  * @note  只做通信维护，不产生任何电机动作，可放心在低优先级任务里跑。
  */
void LinkBridge_Service(uint32_t now)
{
    RobotC2C_Service(now);
}

/**
  * @brief 把本板实测状态打包回传给底盘。
  * @note  只上报确实收到反馈的轴；浮点必须是有限值，
  *        否则底盘 DecodeFeedback 会判为非法帧。
  */
static void build_feedback(gimbal_link_feedback_t *fb, uint32_t now)
{
    fb->flags = 0U;
    fb->view = 0U;
    fb->fault = 0U;
    fb->yaw_deg = 0.0f;
    fb->yaw_speed_rad_s = 0.0f;
    fb->pitch1_deg = 0.0f;
    fb->pitch2_deg = 0.0f;
    fb->yaw_stick_rate_deg_s = 0.0f;
    fb->yaw_mouse_rate_deg_s = 0.0f;

    /* 老框架的反馈结构: Pit=0x11(上), Pit2=0x12(下) */
    if (data_motor.Pit_motor_measure[0].id != 0 || data_motor.Pit_motor_measure[0].p_int != 0)
    {
        fb->flags |= (uint8_t)GIMBAL_LINK_PITCH1_READY;
        fb->pitch1_deg = data_motor.Pit_motor_measure[0].pos;
    }
    if (data_motor.Pit_motor_measure[1].id != 0 || data_motor.Pit_motor_measure[1].p_int != 0)
    {
        fb->flags |= (uint8_t)GIMBAL_LINK_PITCH2_READY;
        fb->pitch2_deg = data_motor.Pit_motor_measure[1].pos;
    }

    /* yaw: 优先 IMU 累计角，其次电机编码器 */
    if (imu_ready())
    {
        fb->flags |= (uint8_t)GIMBAL_LINK_YAW_READY;
        fb->flags |= (uint8_t)GIMBAL_LINK_IMU_VALID;
        fb->yaw_deg = data_ins.yaw_total;
        fb->yaw_speed_rad_s = data_ins.gyro_yaw;
    }
    else
    {
        fb->yaw_deg = data_motor.Yaw_motor_measure.pos;
    }

    /* 链路不通或输出被全局保护关闭，都算故障 */
    if (!link_ctrl.online || !ROBOT_MOTOR_OUTPUT_ENABLED)
        fb->fault = 1U;

    (void)now;
}

/**
  * @brief 刷新操控输入并回传反馈。
  * @param now HAL_GetTick()
  * @note  顺序很重要：GimbalLink_Update 会同时"收"本轮命令和"发"上一轮反馈，
  *        所以先 Update 再 SetFeedback，本轮采集的反馈下一轮发出。
  */
void LinkBridge_Update(uint32_t now)
{
    /* ---- 收：解码底盘操控，同时发布上一轮反馈 ---- */
    GimbalLink_Update(now);

    /* ---- 取带过期修正的快照 ----
     * 必须用返回值，不能读全局 gimbal_link_input.online：
     * 前者叠加了 source_age_ms 与接收延迟，能识别"底盘一直发旧数据"。 */
    gimbal_link_input_t in;
    bool online = GimbalLink_GetInput(&in);

    link_ctrl.online = online;
    link_ctrl.motion_allowed = in.motion_allowed;
    link_ctrl.firing_allowed = in.firing_allowed;
    link_ctrl.rearm_required = in.rearm_required;
    link_ctrl.ammo_mode = in.ammo_mode;
    link_ctrl.yaw_stick = in.command.yaw_stick;
    link_ctrl.pitch_stick = in.command.pitch_stick;
    link_ctrl.raw_wheel = in.command.raw_wheel;
    link_ctrl.mouse_dx = in.mouse_dx;
    link_ctrl.mouse_dy = in.mouse_dy;
    link_ctrl.keys_pressed = in.keys_pressed;
    link_ctrl.chassis_mode = in.command.chassis_mode;
    link_ctrl.view = in.command.view;
    link_ctrl.mouse_buttons = in.command.mouse_buttons;
    link_ctrl.last_rx_ms = in.received_ms;
    link_ctrl.invalid_messages = in.invalid_messages;
    link_ctrl.tx_rejected = in.tx_rejected;

    /* ---- 发：汇总实测后交给 GimbalLink ---- */
    gimbal_link_feedback_t fb;
    build_feedback(&fb, now);
    GimbalLink_SetFeedback(&fb, now);
}
