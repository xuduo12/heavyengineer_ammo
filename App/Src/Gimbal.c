/**
  * @file    Gimbal.c
  * @brief   云台任务：俯仰/横滚状态机 + 板间通信业务刷新
  *
  * ===========================================================================
  * 一、电机映射（务必先看这一段）
  * ===========================================================================
  *   数据槽位                          实际电机      说明
  *   data_motor.Pit_motor_measure[0]   0x11          俯仰主驱动
  *   data_motor.Pit_motor_measure[1]   0x12          俯仰从驱动
  *   data_motor.Pit_motor_measure[2]   0x13          **Yaw 驱动**
  *
  *   槽位 [2] 名字叫 Pit，实际是 Yaw —— 这是历史遗留命名（data_motor_t 里
  *   同时存在一个从未被使用的 Yaw_motor_measure）。本文件按"槽位 -> 电机"
  *   的真实接线使用，阅读时请以本表为准。
  *
  * ===========================================================================
  * 二、单位约定
  * ===========================================================================
  *   data_motor.Pit_motor_measure[].pos   弧度
  *   data_ins.pitch                       IMU 欧拉角，度
  *   VT13_data_rc.angle_pitch             相对进入 BACK 时的偏移量，度
  *
  * ===========================================================================
  * 三、控制来源
  * ===========================================================================
  *   本文件目前直接读本板 VT13 遥控器（VT13_data_rc）驱动状态机。
  *   板间通信已经打通（Link_Update 在下方 tick 里调用），
  *   如果要改成"底盘下发命令控制云台"，把判断里的 status 换成：
  *       link_input_t in;
  *       Link_Input_Read(&in);
  *       uint8_t status = in.command.chassis_mode;   // 或 in.motion_allowed
  *   注意：Link_Input_* 系列已经做完全部安全联锁，不要绕过它们直接用原始值。
  *
  * ===========================================================================
  * 四、状态机
  * ===========================================================================
  *   ZERO      : 停机（默认，电机零力矩）
  *   FRONT     : 前向角度
  *   BACK      : 后向角度，摇杆可微调 pitch
  *   FRONT2BACK: FRONT -> BACK 过渡，pos > F2B_DONE_POS 后落到 BACK
  *   BACK2FRONT: BACK -> FRONT 过渡，pos < B2F_DONE_POS 后落到 FRONT
  *   DIAOSHE   : 吊射，status_ammo 退出 1 后回到 BACK
  */
#include "Gimbal.h"

#include "Link.h"
#include "LinkGimbal.h"
#include "RobotConfig.h"
#include "cmsis_os.h"
#include "motor.h"
#include "struct_typedef.h"

/* ==========================================================================
 * 全局单例（定义在各自模块里，本文件只读）
 * ========================================================================== */
/** 全车电机反馈（motor.c 定义，CAN 中断里由 CAN_motor.c 填充） */
extern data_motor_t data_motor;
/** VT13 遥控器挡位与积分量（VT13_rc_ctrl.c 维护） */
extern VT13_data_rc_t VT13_data_rc;
/** HAL 的 CAN1 句柄（can.c 定义） */
extern CAN_HandleTypeDef hcan1;

/* ==========================================================================
 * 机械限位与目标位置（单位：弧度）
 * ========================================================================== */
#define PITCH_POS_MIN     0.27752f  /* 俯仰机械下限 */
#define PITCH_POS_MAX     1.31285f  /* 俯仰机械上限 */

/* 各状态的目标位置 */
#define PITCH_FRONT_POS    (-0.01048f)  /* FRONT / BACK2FRONT 时 0x11 的目标 */
#define PITCH_BACK_POS     1.11906f     /* BACK / FRONT2BACK 时 0x12 的目标 */
#define PITCH_F2B01_POS    1.15988f     /* FRONT2BACK 过渡时 0x11 的目标 */
#define PITCH_DIAOSHE_POS  0.3478f      /* 吊射时 0x11 的目标 */
#define PITCH_FRONT02_POS  (-0.00858f)  /* FRONT / BACK2FRONT 时 0x12 的目标 */

/* 过渡态完成判据（看 0x12 的位置） */
#define F2B_DONE_POS      1.1f   /* pos > 此值视为已经到 BACK */
#define B2F_DONE_POS      0.01f  /* pos < 此值视为已经到 FRONT */

/* Yaw 轴（0x13）机械限位 */
#define YAW_POS_MIN       (-0.91306f) /* 右侧极限 */
#define YAW_POS_MAX       0.83829f    /* 左侧极限 */

#define DEG2RAD (3.14159265358979f / 180.0f)
#define RAD2DEG (180.0f / 3.14159265358979f)

/* 任务周期：1ms 基准分频到 4ms（250Hz） */
#define GIMBAL_TICK_DIV 4

/* 电机电流/力矩占位：MIT 控制里未使用的量统一传 0 */
#define GIMBAL_NO_VEL 0.0f

/* ==========================================================================
 * 全局状态
 * ========================================================================== */

/** 当前俯仰模式，全局可读（Gimbal.h 里 extern）。 */
gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;

/* ==========================================================================
 * 内部状态
 * ========================================================================== */
static float   yaw_pos0;      /**< Yaw 零点对应的电机位置（弧度），首次使能时记录 */
static uint8_t yaw_inited;    /**< Yaw 零点是否已记录 */
static float   back_pos0;     /**< 进入 BACK 时的 0x11 位置（弧度），摇杆偏移的基准 */

/* ==========================================================================
 * 内部辅助
 * ========================================================================== */

/**
  * @brief 按上报错误码决定是否使能俯仰/横滚三轴
  * @note  err == 0 表示电机自检正常（无过温/过压/通讯丢失等）。
  *        已经使能的电机重复调用 enable 是无害的。
  */
static void Gimbal_EnableMotors(void)
{
    if (data_motor.Pit_motor_measure[0].err == 0)
        DM_motor_enable(&hcan1, 0x1);
    if (data_motor.Pit_motor_measure[1].err == 0)
        DM_motor_enable(&hcan1, 0x2);
    if (data_motor.Pit_motor_measure[2].err == 0)
        DM_motor_enable(&hcan1, 0x3);
}

/**
  * @brief 计算 Yaw 轴目标位置并做机械限位
  * @retval 限位后的目标位置（弧度）
  * @note  目标 = 零点位置 + 摇杆积分偏移（度换算成弧度）。
  *        越界时把积分量反算回去钳住，避免继续推杆时无限累积。
  */
static float Gimbal_YawTarget(void)
{
    /* 首次进入时以当前电机位置作为零点（即"正对前方"） */
    if (!yaw_inited)
    {
        yaw_pos0 = data_motor.Pit_motor_measure[2].pos;
        yaw_inited = 1;
        VT13_data_rc.angle_yaw = 0.0f;
    }

    float target = yaw_pos0 + VT13_data_rc.angle_yaw * DEG2RAD;

    if (target > YAW_POS_MAX)
    {
        target = YAW_POS_MAX;
        VT13_data_rc.angle_yaw = (target - yaw_pos0) * RAD2DEG;
    }
    else if (target < YAW_POS_MIN)
    {
        target = YAW_POS_MIN;
        VT13_data_rc.angle_yaw = (target - yaw_pos0) * RAD2DEG;
    }

    return target;
}

/**
  * @brief 计算 BACK 状态下 0x11 的目标位置（叠加摇杆微调）
  * @retval 目标位置（弧度）
  * @note  只读 VT13_data_rc.angle_pitch，不写回 —— VT13_read_data 是另一个
  *        同优先级任务，在这里写回会与它的积分互相覆盖，表现为"摇杆推不动"。
  */
static float Gimbal_BackTarget(void)
{
    float lo_deg = (PITCH_POS_MIN - back_pos0) * RAD2DEG;
    float hi_deg = (PITCH_POS_MAX - back_pos0) * RAD2DEG;
    float off_deg = VT13_data_rc.angle_pitch;

    /* 越界时把积分变量钳回限位，防止继续推杆时无限累积 */
    if (off_deg > hi_deg)
    {
        off_deg = hi_deg;
        VT13_data_rc.angle_pitch = hi_deg;
    }
    else if (off_deg < lo_deg)
    {
        off_deg = lo_deg;
        VT13_data_rc.angle_pitch = lo_deg;
    }

    return back_pos0 + off_deg * DEG2RAD;
}

/**
  * @brief 取本板实测状态，打包成待发反馈
  * @note  只上报"确实收到过反馈"的轴：电机反馈帧没来时保持
  *        READY 位为 0，而不是填 0 冒充实测值。
  *        yaw 优先用 IMU 累计角，IMU 尚未收敛时退回编码器角度。
  */
static void Gimbal_BuildFeedback(link_feedback_snapshot_t *fb)
{
    /* 先整体清零：保证不会把上次的残留值发出去 */
    *fb = (link_feedback_snapshot_t){0};

    /* ---- 俯仰两路（0x11 / 0x12） ---- */
    if (data_motor.Pit_motor_measure[0].id != 0 || data_motor.Pit_motor_measure[0].p_int != 0)
    {
        fb->flags |= (uint8_t)LINK_FB_PITCH1_READY;
        fb->pitch1_deg = data_motor.Pit_motor_measure[0].pos * RAD2DEG;
    }
    if (data_motor.Pit_motor_measure[1].id != 0 || data_motor.Pit_motor_measure[1].p_int != 0)
    {
        fb->flags |= (uint8_t)LINK_FB_PITCH2_READY;
        fb->pitch2_deg = data_motor.Pit_motor_measure[1].pos * RAD2DEG;
    }

    /* ---- Yaw：优先 IMU 累计角 ---- */
    float qn = data_ins.q[0] * data_ins.q[0] + data_ins.q[1] * data_ins.q[1] +
               data_ins.q[2] * data_ins.q[2] + data_ins.q[3] * data_ins.q[3];
    if (qn > 0.5f)
    {
        fb->flags |= (uint8_t)LINK_FB_YAW_READY;
        fb->flags |= (uint8_t)LINK_FB_IMU_VALID;
        fb->yaw_deg = data_ins.yaw_total;
        fb->yaw_speed_rad_s = data_ins.gyro_yaw;
    }
    else
    {
        /* IMU 未收敛：用编码器角度兜底（不一定置 READY，视是否收到反馈而定） */
        fb->yaw_deg = data_motor.Pit_motor_measure[2].pos * RAD2DEG;
    }

    /* ---- 链路不通或输出被全局保护关闭，都算故障，明确告知底盘 ---- */
    if (!Link_Input_Online() || !ROBOT_MOTOR_OUTPUT_ENABLED)
        fb->fault = 1U;
}

/* ==========================================================================
 * 主任务
 * ========================================================================== */

void Gimbal_Task(void const *argument)
{
    (void)argument;

    /* ---- 上电先使能三轴，给电机一点时间完成自检 ---- */
    DM_motor_enable(&hcan1, 0x1);
    osDelay(1);
    DM_motor_enable(&hcan1, 0x2);
    osDelay(1);
    DM_motor_enable(&hcan1, 0x3);
    osDelay(1);

    /* ---- 状态机跨周期状态 ---- */
    uint8_t last_status = 0;                  /* 上一拍的挡位 */
    gimbal_mode_e prev_mode = GIMBAL_MODE_ZERO;/* 上一拍的模式 */

    uint8_t tick_div = 0;

    while (1)
    {
        /* ---- 1ms 基准分频到 4ms，保证状态机严格 250Hz ---- */
        if (++tick_div < GIMBAL_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        /* ---- 板间通信业务：收操控命令 + 发实测反馈 ----
         * 顺序很重要：Link_Update 同时"收"本轮命令和"发"上一轮反馈，
         * 之后再 SetFeedback，于是本轮采集的实测会在下一轮发出。 */
        Link_Update(HAL_GetTick());

        /* ---- 状态机输入 ---- */
        uint8_t status = VT13_data_rc.status_gimbal;
        float pos1 = data_motor.Pit_motor_measure[1].pos; /* 0x12 位置，用于过渡判据 */

        /* ---- 进入 BACK 的瞬间：记录电机基准，摇杆偏移清零 ---- */
        if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
        {
            back_pos0 = data_motor.Pit_motor_measure[0].pos;
            VT13_data_rc.angle_pitch = 0.0f;
        }
        prev_mode = gimbal_mode;

        switch (gimbal_mode)
        {
            /* ---------------------------------------------------- ZERO */
            case GIMBAL_MODE_ZERO:
                /* 零力矩保持：不锁死也不掉电，便于随时切回其他模式 */
                DM_motor_enable(&hcan1, 0x1);
                DM_motor_MIT_ctrl(&hcan1, 0x1, 0, GIMBAL_NO_VEL, 0, 0, 0);
                osDelay(1);
                DM_motor_enable(&hcan1, 0x2);
                DM_motor_MIT_ctrl(&hcan1, 0x2, 0, GIMBAL_NO_VEL, 0, 0, 0);
                osDelay(1);
                DM_motor_enable(&hcan1, 0x3);
                DM_motor_MIT_ctrl(&hcan1, 0x3, 0, GIMBAL_NO_VEL, 0, 0, 0);
                osDelay(1);
                /* 挡位变 1 -> 往回走进 BACK2FRONT；变 2 -> 直接对齐 BACK */
                if (status != last_status)
                {
                    if (status == 1)
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    else if (status == 2)
                        gimbal_mode = GIMBAL_MODE_BACK;
                }
                break;

            /* --------------------------------------------------- FRONT */
            case GIMBAL_MODE_FRONT:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_FRONT_POS, GIMBAL_NO_VEL, 50.0f, 1.0f, -0.5f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_FRONT02_POS, GIMBAL_NO_VEL, 300.0f, 5.0f, -1.8f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), GIMBAL_NO_VEL, 200.0f, 0.5f, 0);
                osDelay(1);
                /* 挡位变 2 -> 往后走进 FRONT2BACK；变 0 -> 停 */
                if (status != last_status)
                {
                    if (status == 2)
                        gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    else if (status == 0)
                        gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* ---------------------------------------------------- BACK */
            case GIMBAL_MODE_BACK:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, Gimbal_BackTarget(), GIMBAL_NO_VEL, 100.0f, 0.5f, 0);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS, GIMBAL_NO_VEL, 500.0f, 5.0f, 3.8f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), GIMBAL_NO_VEL, 200.0f, 0.5f, 0);
                osDelay(1);
                /* 吊射优先：status_ammo == 1 时切入 DIAOSHE */
                if (VT13_data_rc.status_ammo == 1)
                {
                    gimbal_mode = GIMBAL_MODE_DIAOSHE;
                }
                else if (status != last_status)
                {
                    if (status == 1)
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    else if (status == 0)
                        gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* ---------------------------------------------- BACK2FRONT */
            case GIMBAL_MODE_BACK2FRONT:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_FRONT_POS, GIMBAL_NO_VEL, 6.0f, 1.0f, 0);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_FRONT02_POS, -0.1f, 10.0f, 3.0f, -0.7f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), GIMBAL_NO_VEL, 200.0f, 0.5f, 0);
                osDelay(1);
                if (pos1 < B2F_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status != last_status)
                {
                    /* 过渡中改拨：变 2 -> 改走 FRONT2BACK；变 0 -> 停 */
                    if (status == 2)
                        gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    else if (status == 0)
                        gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* ---------------------------------------------- FRONT2BACK */
            case GIMBAL_MODE_FRONT2BACK:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_F2B01_POS, GIMBAL_NO_VEL, 6.0f, 1.0f, 0);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS, 0.1f, 10.0f, 3.0f, 0.8f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), GIMBAL_NO_VEL, 400.0f, 0.5f, 0);
                osDelay(1);
                if (pos1 > F2B_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
                else if (status != last_status)
                {
                    /* 过渡中改拨：变 0 -> 停；变 1 -> 反向走 BACK2FRONT */
                    if (status == 0)
                        gimbal_mode = GIMBAL_MODE_ZERO;
                    else if (status == 1)
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
                break;

            /* ------------------------------------------------- DIAOSHE */
            case GIMBAL_MODE_DIAOSHE:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_DIAOSHE_POS, GIMBAL_NO_VEL, 100.0f, 0.5f, -1.5f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS, GIMBAL_NO_VEL, 500.0f, 5.0f, 3.8f);
                osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), GIMBAL_NO_VEL, 400.0f, 0.5f, 0);
                osDelay(1);
                /* 退出吊射挡 -> 回到 BACK */
                if (VT13_data_rc.status_ammo != 1)
                    gimbal_mode = GIMBAL_MODE_BACK;
                break;

            default:
                gimbal_mode = GIMBAL_MODE_ZERO;
                break;
        }

        /* ---- 记录本拍挡位，供下一拍做边沿判断 ---- */
        if (status != last_status)
            last_status = status;

        /* ---- 上报本板实测，供 Link_Update 下一拍打包外发 ---- */
        link_feedback_snapshot_t fb;
        Gimbal_BuildFeedback(&fb);
        Link_SetFeedback(&fb, HAL_GetTick());

        osDelay(1); /* 回到 1ms 基准，由 tick_div 分频到 4ms */
    }
}
