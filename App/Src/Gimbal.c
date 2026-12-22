/**
  * @file    Gimbal.c
  * @brief   云台俯仰任务: 五状态机 + BACK 状态下用遥控器摇杆调 pitch
  *
  * 电机映射:
  *   0x1 -> Pit_motor_measure[0], 俯仰主驱动
  *   0x2 -> Pit_motor_measure[1], 俯仰从驱动
  *
  * 单位约定:
  *   data_motor.Pit_motor_measure[].pos  弧度
  *   data_ins.pitch                      IMU 欧拉角, 度
  *   VT13_data_rc.angle_pitch            相对进入 BACK 时的偏移量, 度
  */
#include "Gimbal.h"
#include "cmsis_os.h"
#include "struct_typedef.h"
#include "motor.h"
#include "UART_miniPC.h"
#include "VT13_rc_ctrl.h"
#include "dm_imu.h"
#include "CAN_receive.h"
#include "Chassis.h"
#include "remote_control.h"

/* ==========================================================================
 * 机械限位(弧度)
 * ========================================================================== */
#define PITCH_POS_MIN     0.27752f    /* 电机位置下限 */
#define PITCH_POS_MAX     1.31285f    /* 电机位置上限 */

/* 各状态的目标位置(弧度) */
#define PITCH_FRONT_POS    (-0.01048f)   /* FRONT / BACK2FRONT 的 0x1 目标位置 */
#define PITCH_BACK_POS     1.11906f      /* BACK / FRONT2BACK 的 0x2 目标位置 */
#define PITCH_F2B01_POS    1.15988f      /* FRONT2BACK 的 0x1 目标位置 */
#define PITCH_DIAOSHE_POS  0.3478f       /* 吊射角度(0x1) */
#define PITCH_FRONT02_POS  (-0.00858f)   /* FRONT / BACK2FRONT 的 0x2 目标位置 */

/* 进入过渡态的判定门限(0x2 电机位置, 弧度) */
#define F2B_DONE_POS      1.1f        /* FRONT2BACK: pos > 此值即到达 BACK */
#define B2F_DONE_POS      0.01f       /* BACK2FRONT: pos < 此值即到达 FRONT */

/* ---- Yaw 轴(0x3)机械限位, 单位弧度 ---- */
#define YAW_POS_MIN       (-0.91306f) /* 右侧极限 */
#define YAW_POS_MAX       0.83829f    /* 左侧极限 */

#define DEG2RAD           (3.14159265f / 180.0f)
#define RAD2DEG           (180.0f / 3.14159265f)

/* 任务周期: 统一 1ms 基准, 每 GIMBAL_TICK_DIV 拍执行一次(250Hz) */
#define GIMBAL_TICK_DIV   4

/* ==========================================================================
 * 自瞄开关（唯一开关）
 * --------------------------------------------------------------------------
 *   0 = 原来的行为：BACK 模式用遥控器摇杆控制（Gimbal_YawTarget / angle_pitch）
 *   1 = 自瞄行为：  BACK 模式用 USART1 收到的自瞄目标角控制
 *
 * 改成 1 时还会在 Data_Task 里自动初始化 USART1 自瞄接收（见 Data.c）。
 * 这个宏同时控制 Gimbal.c 与 Data.c 里的自瞄相关代码。
 * ========================================================================== */
#define GIMBAL_USE_AIM  1

/* ==========================================================================
 * 外部变量
 * ========================================================================== */
extern data_g2c_gimbal_t     data_g2c_gimbal;
extern data_ins_t            data_ins;
extern data_motor_t          data_motor;
extern data_rc_t             data_rc;
extern VT13_data_rc_t        VT13_data_rc;
extern RC_ctrl_t             rc_ctrl;
extern data_referee_t        data_referee;
extern data_miniPC_aim_t     data_miniPC_aim;   /* 自瞄目标（USART1 接收，见 UART_miniPC.h） */
extern data_c2g_gimbal_t     data_c2g_gimbal;
extern data_c2g_chassis_t    data_c2g_chassis;

/* 云台俯仰模式, 全局可读 */
gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;

/* ==========================================================================
 * 内部辅助
 * ========================================================================== */

/** @brief 按上报状态决定是否使能俯仰电机 */
static void Gimbal_EnableMotors(void)
{
    if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
    if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
    if (data_motor.Pit_motor_measure[2].err == 0) DM_motor_enable(&hcan1, 0x3);
}

/* ---- Yaw 轴(0x3)控制 ----
 * 目标位置 = yaw_pos0 + 摇杆积分偏移
 *   yaw_pos0 : 进入使能时的电机位置(弧度), 即"正对角度"的零点
 *   angle_yaw: ch[3] 积分出来的偏移量(度), 在 VT13_read_data 里累加
 * IMU 的 yaw_total 仅作参考/调试, 限位用电机位置判断。
 */
static float yaw_pos0    = 0.0f;    /* 零点对应的电机位置(弧度) */
static uint8_t yaw_inited = 0;      /* 是否已记录零点 */

/**
  * @brief 确保 yaw 零点已记录
  * @note  首次进入时以当前电机位置作为零点("正对角度")。
  *        手动控制（Gimbal_YawTarget）和自瞄控制都要先调这个，
  *        否则 yaw_pos0 还是 0，目标位置会算错。
  */
static void Gimbal_YawZeroInit(void)
{
    if (!yaw_inited)
    {
        yaw_pos0    = data_motor.Pit_motor_measure[2].pos;
        yaw_inited  = 1;
        VT13_data_rc.angle_yaw = 0.0f;
    }
}

/**
  * @brief 更新 Yaw 轴目标位置并限位
  * @retval 限位后的目标位置(弧度)
  */
static float Gimbal_YawTarget(void)
{
    Gimbal_YawZeroInit();

    /* 度 -> 弧度, 叠加到零点上 */
    float target = yaw_pos0 + VT13_data_rc.angle_yaw * DEG2RAD;

    /* 限位: 越界则把积分量钳回去, 避免继续推杆时无限累积 */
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

/* ==========================================================================
 * 自瞄控制辅助（USART1 接收到 data_miniPC_aim）
 * --------------------------------------------------------------------------
 * 自瞄下发的是**相对角**（相对"收到这一帧时的电机位置"），单位**弧度**
 *（自瞄侧新协议已从 0.01° 改成弧度发，这里不再做任何换算）。
 *
 *     目标位置 = 基准（收到帧时的电机位置） + 自瞄角
 *
 * 基准由调用方在收到新帧时记录（见 case GIMBAL_MODE_BACK）。
 * ========================================================================== */

/**
  * @brief 自瞄 yaw 目标（弧度）
  * @param base_yaw 收到这一帧时的 yaw 电机位置（弧度）
  */
static float Gimbal_AimYaw(float base_yaw)
{
    return base_yaw + data_miniPC_aim.yaw_abs;
}

/**
  * @brief 自瞄 pitch 目标（弧度）
  * @param base_pitch 收到这一帧时的 pitch 电机位置（弧度）
  */
static float Gimbal_AimPitch(float base_pitch)
{
    return base_pitch + data_miniPC_aim.pitch_abs;
}

/* ==========================================================================
 * 主任务
 * ========================================================================== */
void Gimbal_Task(void const * argument)
{
    /* ---------------- 云台模式状态机 ----------------
     * ZERO        : 停机(默认)
     * FRONT       : 前向角度
     * BACK        : 后向角度, 摇杆可调 pitch（← 改为自瞄控制）
     * FRONT2BACK  : FRONT -> BACK 的过渡, pos > F2B_DONE_POS 后落到 BACK
     * BACK2FRONT  : BACK -> FRONT 的过渡, pos < B2F_DONE_POS 后落到 FRONT
     * DIAOSHE     : 吊射, status_ammo 退出 1 后回到 BACK
     */
    static uint8_t       last_status = 0;                    /* 上一拍的 status_gimbal */
    /* 下面两个只在被注释掉的旧 BACK 摇杆控制里用，现在一起注释掉，
     * 以免触发"unused variable"告警。要恢复手动控制时一并解开。 */
    // static gimbal_mode_e prev_mode   = GIMBAL_MODE_ZERO;  /* 上一拍的模式 */
    // static float back_pos0 = 0.0f;   /* 进入 BACK 时的 0x1 电机位置(弧度) */

    DM_motor_enable(&hcan1, 0x1);osDelay(1);
    DM_motor_enable(&hcan1, 0x2);osDelay(1);
    DM_motor_enable(&hcan1, 0x3);osDelay(1);
    uint8_t tick_div = 0;

    while (1)
    {
        /* 1ms 基准分频: 未到 4ms 直接跳过, 保证状态机严格 250Hz */
        if (++tick_div < GIMBAL_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        uint8_t status = VT13_data_rc.status_gimbal;
        float   pos1   = data_motor.Pit_motor_measure[1].pos;   /* 0x2 位置 */

        /* ---- 进入 BACK 的瞬间: 记录电机基准, 摇杆偏移量清零 ----
         * 注：BACK 的手动摇杆控制已换成自瞄（见 case GIMBAL_MODE_BACK 里
         * 被注释掉的旧代码）。back_pos0 只有那段旧代码在用，所以这里
         * 也一起注释掉，否则会触发"set but not used"告警。
         * 以后要恢复手动控制，把这段和 case 里那段注释一起解开即可。 */
        // if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
        // {
        //     back_pos0 = data_motor.Pit_motor_measure[0].pos;
        //     VT13_data_rc.angle_pitch = 0.0f;
        // }

        // prev_mode = gimbal_mode;   /* 仅旧 BACK 摇杆控制用，见上面的注释 */

        switch (gimbal_mode)
        {
            /* -------------------------------------------------- ZERO */
            case GIMBAL_MODE_ZERO:
                DM_motor_enable(&hcan1, 0x1);
                DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);osDelay(1);
                DM_motor_enable(&hcan1, 0x2);
                DM_motor_MIT_ctrl(&hcan1, 0x2, 0, 0, 0, 0, 0);osDelay(1);
                DM_motor_enable(&hcan1, 0x3);
                DM_motor_MIT_ctrl(&hcan1, 0x3, 0, 0, 0, 0, 0);osDelay(1);
                /* 变 1 -> 往回走进 BACK2FRONT; 变 2 -> 直接对齐 BACK */
                if (status != last_status)
                {
                    if (status == 1)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    }
                    else if (status == 2)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK;
                    }
                }
                break;

            /* ------------------------------------------------- FRONT */
            case GIMBAL_MODE_FRONT:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_FRONT_POS,   0, 50.0f, 1.0f, -0.5f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_FRONT02_POS, 0, 300.0f, 5.0f, -1.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), 0, 200.0f, 0.5f, 0);osDelay(1);
                /* 变 2 -> 往后走进 FRONT2BACK; 变 0 -> 停 */
                if (status != last_status)
                {
                    if (status == 2)
                    {
                        gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    }
                    else if (status == 0)
                    {
                        gimbal_mode = GIMBAL_MODE_ZERO;
                    }
                }
                break;

            /* -------------------------------------------------- BACK */
            case GIMBAL_MODE_BACK:
            {
                /* ================= 自瞄控制（status==2 时生效） =================
                 * 用 USART1 收到的自瞄目标角（data_miniPC_aim）来驱动云台。
                 * 自瞄角是**相对角**（相对"收到这一帧时的电机位置"），所以：
                 *    - 收到新帧（frame_seq 变化）时，记录基准 = 当前电机位置；
                 *    - 之后一直用 基准 + 自瞄角 作为目标，直到下一帧到来。
                 *   （不能每拍都"当前 + 自瞄角"——那样会一直累加，目标永远跑掉）
                 *
                 * yaw 用 0x3（Pit_motor_measure[2]），pitch 用 0x1。
                 * 上位机超时（miniPC_target_online 返回 0）时保持当前角度。 */

                static uint32_t last_seq = 0xFFFFFFFF;
                static float    base_yaw = 0.0f;
                static float    base_pitch = 0.0f;

                Gimbal_EnableMotors();

                /* 自瞄在线：用上位机目标；离线：保持当前位置（不追旧目标） */
                const uint8_t aim_online = miniPC_target_online(HAL_GetTick());

                /* ---- 收到新帧：记录基准（当前电机位置） ---- */
                /* ---- 收到新帧：记录基准（当前电机位置） ---- */
                if (data_miniPC_aim.frame_seq != last_seq)
                {
                    last_seq = data_miniPC_aim.frame_seq;
                    base_yaw = data_motor.Pit_motor_measure[2].pos;
                    base_pitch = data_motor.Pit_motor_measure[0].pos;
                }

                /* 离线时：基准跟着当前走（等价于"保持当前位置"），
                 * 这样下一次上线时目标不会跳到旧基准上 */
                if (!aim_online)
                {
                    base_yaw = data_motor.Pit_motor_measure[2].pos;
                    base_pitch = data_motor.Pit_motor_measure[0].pos;
                }

                /* ---- pitch（0x1）：自瞄目标；0x2 已注释不动 ---- */
                {
                    float aim_pitch = base_pitch; /* 保持：基准 + 0 */
                    if (aim_online)
                        aim_pitch = Gimbal_AimPitch(base_pitch);
                    /* 限位到 BACK 的机械范围内 */
                    if (aim_pitch > PITCH_POS_MAX) aim_pitch = PITCH_POS_MAX;
                    else if (aim_pitch < PITCH_POS_MIN) aim_pitch = PITCH_POS_MIN;

                    DM_motor_MIT_ctrl(&hcan1, 0x1, aim_pitch, 0, 100.0f, 0.5f, 0);osDelay(1);
                    DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS, 0, 500.0f, 5.0f, 3.8f);osDelay(1);
                }

                /* ---- yaw（0x3）：自瞄目标 ---- */
                {
                    float aim_yaw = base_yaw; /* 保持：基准 + 0 */
                    if (aim_online)
                        aim_yaw = Gimbal_AimYaw(base_yaw);
                    /* 限位到 yaw 的机械范围内 */
                    if (aim_yaw > YAW_POS_MAX) aim_yaw = YAW_POS_MAX;
                    else if (aim_yaw < YAW_POS_MIN) aim_yaw = YAW_POS_MIN;

                    DM_motor_MIT_ctrl(&hcan1, 0x3, aim_yaw, 0, 200.0f, 0.5f, 0);osDelay(1);
                }

                /* ===================== 原 BACK 摇杆控制（已注释） =====================
                 * 保留在这里，需要时把这段解注释、并把上面自瞄那两段注释掉即可。
                 * 注意: 这里只读 angle_pitch, 不写回。VT13_read_data 是另一个
                 * 同优先级 5ms 任务, 若在此写回会与其积分互相覆盖导致摇杆不动。
                 *
                 * float lo_deg = (PITCH_POS_MIN - back_pos0) * RAD2DEG;
                 * float hi_deg = (PITCH_POS_MAX - back_pos0) * RAD2DEG;
                 * float off_deg = VT13_data_rc.angle_pitch;
                 *
                 * // 越界时把积分变量钳回限位, 防止继续推杆时无限累积
                 * if (off_deg > hi_deg)
                 * {
                 *     off_deg = hi_deg;
                 *     VT13_data_rc.angle_pitch = hi_deg;
                 * }
                 * else if (off_deg < lo_deg)
                 * {
                 *     off_deg = lo_deg;
                 *     VT13_data_rc.angle_pitch = lo_deg;
                 * }
                 *
                 * Gimbal_EnableMotors();
                 * DM_motor_MIT_ctrl(&hcan1, 0x1, back_pos0 + off_deg * DEG2RAD, 0, 100.0f, 0.5f, 0);osDelay(1);
                 * // DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS, 0, 500.0f, 5.0f, 3.8f);osDelay(1);
                 * DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), 0, 200.0f, 0.5f, 0);osDelay(1);
                 * ==================================================================== */
            }
                /* 吊射优先: status_ammo == 1 时切入 DIAOSHE */
                if (VT13_data_rc.status_ammo == 1)
                {
                    gimbal_mode = GIMBAL_MODE_DIAOSHE;
                }
                /* 变 1 -> 往回走进 BACK2FRONT; 变 0 -> 停 */
                else if (status != last_status)
                {
                    if (status == 1)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    }
                    else if (status == 0)
                    {
                        gimbal_mode = GIMBAL_MODE_ZERO;
                    }
                }
                break;

            /* -------------------------------------------- BACK2FRONT */
            case GIMBAL_MODE_BACK2FRONT:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_FRONT_POS,   0,    6.0f, 1.0f, 0);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_FRONT02_POS, -0.1f, 10.0f, 3.0f, -0.7f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), 0, 200.0f, 0.5f, 0);osDelay(1);
                if (pos1 < B2F_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status != last_status)
                {
                    /* 过渡中改拨: 变 2 -> 改走 FRONT2BACK; 变 0 -> 停 */
                    if (status == 2)
                    {
                        gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    }
                    else if (status == 0)
                    {
                        gimbal_mode = GIMBAL_MODE_ZERO;
                    }
                }
                break;

            /* -------------------------------------------- FRONT2BACK */
            case GIMBAL_MODE_FRONT2BACK:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_F2B01_POS,  0,    6.0f, 1.0f, 0);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS,   0.1f, 10.0f, 3.0f, 0.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), 0, 400.0f, 0.5f, 0);osDelay(1);
                if (pos1 > F2B_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
                else if (status != last_status)
                {
                    /* 过渡中改拨: 变 0 -> 停; 变 1 -> 直接对齐 FRONT */
                    if (status == 0)
                    {
                        gimbal_mode = GIMBAL_MODE_ZERO;
                    }
                    else if (status == 1)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    }
                }
                break;

            /* ------------------------------------------------ DIAOSHE */
            case GIMBAL_MODE_DIAOSHE:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan1, 0x1, PITCH_DIAOSHE_POS, 0, 100.0f, 0.5f, -1.5f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x2, PITCH_BACK_POS,    0, 500.0f, 5.0f, 3.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan1, 0x3, Gimbal_YawTarget(), 0, 400.0f, 0.5f, 0);osDelay(1);
                /* status_ammo 退出 1 -> 回到 BACK */
                if (VT13_data_rc.status_ammo != 1)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
                break;

            default:
                gimbal_mode = GIMBAL_MODE_ZERO;
                break;
        }

        if (status != last_status)
        {
            last_status = status;
        }

        osDelay(1);   /* 1ms 基准, 由 tick_div 分频到 4ms */
    }
}
