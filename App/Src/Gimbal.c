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
  *   GIMBAL_RC.angle_pitch            相对进入 BACK 时的偏移量, 度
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
#define PITCH_POS_MIN     0.27829f    /* 电机位置下限 */
#define PITCH_POS_MAX     1.32734f    /* 电机位置上限 */

/* 各状态的目标位置(弧度) */
#define PITCH_FRONT_POS    (-0.01048f)   /* FRONT / BACK2FRONT 的 0x1 目标位置 */
#define PITCH_BACK_POS     1.25f      /* BACK / FRONT2BACK 的 0x2 目标位置 */
#define PITCH_F2B01_POS    1.15988f      /* FRONT2BACK 的 0x1 目标位置 */
#define PITCH_DIAOSHE_POS  0.27829f       /* 吊射角度(0x1) */
#define PITCH_FRONT02_POS  (-0.00858f)   /* FRONT / BACK2FRONT 的 0x2 目标位置 */

/* 进入过渡态的判定门限(0x2 电机位置, 弧度) */
#define F2B_DONE_POS      1.1f        /* FRONT2BACK: pos > 此值即到达 BACK */
#define B2F_DONE_POS      0.01f       /* BACK2FRONT: pos < 此值即到达 FRONT */

/* ---- Yaw 轴(0x3)机械限位, 单位弧度 ---- */
#define YAW_POS_MIN       (-0.87377f) /* 右侧极限 */
#define YAW_POS_MAX       0.83524f    /* 左侧极限 */

#define DEG2RAD           (3.14159265f / 180.0f)
#define RAD2DEG           (180.0f / 3.14159265f)

/* 任务周期: 统一 1ms 基准, 每 GIMBAL_TICK_DIV 拍执行一次(250Hz) */
#define GIMBAL_TICK_DIV   4
/* 自瞄开关 GIMBAL_USE_AIM 定义在 Gimbal.h 里（Data.c 也要用） */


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
#if GIMBAL_USE_AIM
extern data_miniPC_aim_t     data_miniPC_aim;   /* 自瞄目标（USART1 接收，见 UART_miniPC.h） */
#endif
extern data_c2g_gimbal_t     data_c2g_gimbal;
extern data_c2g_chassis_t    data_c2g_chassis;

/* 云台俯仰模式, 全局可读 */
gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;

#if GIMBAL_USE_AIM
/* 自瞄目标位置（弧度），Gimbal_Task 每拍更新，可全局读/调试 */
float aim_yaw, aim_pitch;
float aim_start_yaw, aim_start_pitch;   /* 进 BACK 时的电机位置(起点) */
float aim_acc_yaw, aim_acc_pitch;       /* 自瞄增量累加值(弧度) */
#endif

/* 调参用假目标（GIMBAL_TEST_TARGET=1 时生效，可实时改） */
float aim_test_yaw   = 0.40f;
float aim_test_pitch = 1.30f;

/* ==========================================================================
 * 内部辅助
 * ========================================================================== */

/** @brief 按上报状态决定是否使能俯仰电机 */
static void Gimbal_EnableMotors(void)
{
    if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan2, 0x1);
    if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan2, 0x2);
    if (data_motor.Pit_motor_measure[2].err == 0) DM_motor_enable(&hcan2, 0x3);
}

/* ---- Yaw 轴(0x3)控制 ----
 * 目标位置 = yaw_pos0 + 摇杆积分偏移
 *   yaw_pos0 : 进入使能时的电机位置(弧度), 即"正对角度"的零点
 *   angle_yaw: ch[3] 积分出来的偏移量(度), 在 VT13_read_data 里累加
 * IMU 的 yaw_total 仅作参考/调试, 限位用电机位置判断。
 */
static float yaw_pos0    = 0.0f;    /* 零点对应的电机位置(弧度) */
static uint8_t yaw_inited = 0;      /* 是否已记录零点 */

/* ---- 遥控器摇杆自积分（DT7 用） ----
 * DT7 的 angle_pitch/angle_yaw 语义和量级跟 VT13 不一样（单位、系数、限位都不同），
 * 所以不直接用 remote_control.c 的结果，这里自己按 ch 积分一套：
 *   ch[2] = yaw 摇杆, ch[3] = pitch 摇杆（注意和 VT13 的 ch 分配相反）
 * 积分结果与 VT13 保持同样的量级（每拍 ch/2000 度），单位度。
 */
#if GIMBAL_RC_SOURCE == 1
static float gimbal_yaw_deg   = 0.0f;   /* 摇杆积分的 yaw 偏移(度) */
static float gimbal_pitch_deg = 0.0f;   /* 摇杆积分的 pitch 偏移(度) */

/** @brief 每 4ms 调用一次：按 DT7 的 ch 积分出角度偏移(度) */
static void Gimbal_RcIntegrate(void)
{
    const RC_ctrl_t *rc = data_rc.RC_ctrl;
    if (!rc)
        return;
    gimbal_pitch_deg -= rc->rc.ch[3] / 1200.0f;   /* 上推变小 */
    gimbal_yaw_deg   -= rc->rc.ch[2] / 1200.0f;
}
#endif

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
        GIMBAL_RC.angle_yaw = 0.0f;
    }
}

/**
  * @brief 更新 Yaw 轴目标位置并限位
  * @retval 限位后的目标位置(弧度)
  */
static float Gimbal_YawTarget(void)
{
    Gimbal_YawZeroInit();

#if GIMBAL_RC_SOURCE == 1
    /* DT7：用 Gimbal 自己积分的角度（度） */
    float yaw_deg = gimbal_yaw_deg;
#else
    float yaw_deg = GIMBAL_RC.angle_yaw;
#endif

    /* 度 -> 弧度, 叠加到零点上 */
    float target = yaw_pos0 + yaw_deg * DEG2RAD;

    /* 限位: 越界则把积分量钳回去, 避免继续推杆时无限累积 */
    if (target > YAW_POS_MAX)
    {
        target = YAW_POS_MAX;
#if GIMBAL_RC_SOURCE == 1
        gimbal_yaw_deg = (target - yaw_pos0) * RAD2DEG;
#else
        GIMBAL_RC.angle_yaw = (target - yaw_pos0) * RAD2DEG;
#endif
    }
    else if (target < YAW_POS_MIN)
    {
        target = YAW_POS_MIN;
#if GIMBAL_RC_SOURCE == 1
        gimbal_yaw_deg = (target - yaw_pos0) * RAD2DEG;
#else
        GIMBAL_RC.angle_yaw = (target - yaw_pos0) * RAD2DEG;
#endif
    }

    return target;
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
    static gimbal_mode_e prev_mode   = GIMBAL_MODE_ZERO;     /* 上一拍的模式 */
#if GIMBAL_USE_AIM
    static uint32_t aim_seq;                        /* 已处理的自瞄帧序号 */
#else
    static float back_pos0 = 0.0f;
#endif

    DM_motor_enable(&hcan2, 0x1);osDelay(1);
    DM_motor_enable(&hcan2, 0x2);osDelay(1);
    DM_motor_enable(&hcan2, 0x3);osDelay(1);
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

        uint8_t status = GIMBAL_RC.status_gimbal;
        float   pos1   = data_motor.Pit_motor_measure[1].pos;   /* 0x2 位置 */

#if GIMBAL_RC_SOURCE == 1
        Gimbal_RcIntegrate();      /* DT7：自己积分摇杆（每 4ms 一次） */
#endif

        /* ---- 切换云台状态时：yaw 归零、零点也清 0 ---- */
        bool mode_changed = (gimbal_mode != prev_mode);
#if GIMBAL_USE_AIM
        /* ---- 进入 BACK 的瞬间: 记录起点, 累加器清零 ---- */
        if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
        {
            aim_start_yaw   = data_motor.Pit_motor_measure[2].pos;
            aim_start_pitch = data_motor.Pit_motor_measure[0].pos;
            aim_acc_yaw     = 0.0f;
            aim_acc_pitch   = 0.0f;
        }
#else
        /* ---- 进入 BACK 的瞬间: 记录电机基准, 摇杆偏移量清零 ---- */
        if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
        {
            back_pos0 = data_motor.Pit_motor_measure[0].pos;
            GIMBAL_RC.angle_pitch = 0.0f;
#if GIMBAL_RC_SOURCE == 1
            gimbal_pitch_deg = 0.0f;
#endif
        }
#endif
        prev_mode = gimbal_mode;

        if (mode_changed)
        {
            /* yaw 归零：零点 = 0，摇杆积分清 0，目标就是 0 弧度 */
            yaw_pos0 = 0.0f;
            yaw_inited = 1;              /* 置 1，防止 YawZeroInit 再覆盖回当前值 */
            GIMBAL_RC.angle_yaw = 0.0f;
#if GIMBAL_RC_SOURCE == 1
            gimbal_yaw_deg = 0.0f;
#endif
        }

        /* ---- 上报给自瞄上位机：当前编码器角度（弧度）+ 状态/故障 ---- */
        {
            uint8_t st = 0, flt = 0;
            if (gimbal_mode != GIMBAL_MODE_ZERO)
                st |= UART_MINIPC_ST_READY;
            if (data_motor.Pit_motor_measure[0].err ||
                data_motor.Pit_motor_measure[1].err ||
                data_motor.Pit_motor_measure[2].err)
            {
                st |= UART_MINIPC_ST_FAULT;
                flt = UART_MINIPC_FAULT_OTHER;
            }
            miniPC_set_state(data_motor.Pit_motor_measure[2].pos,   /* yaw 0x3 */
                             data_motor.Pit_motor_measure[0].pos,   /* pitch 0x1 */
                             st, flt);
        }

        switch (gimbal_mode)
        {
            /* -------------------------------------------------- ZERO */
            case GIMBAL_MODE_ZERO:
                DM_motor_enable(&hcan2, 0x1);
                DM_motor_MIT_ctrl(&hcan2, 0x1, 0, 0, 0, 0, 0);osDelay(1);
                DM_motor_enable(&hcan2, 0x2);
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_BACK_POS, 0, 500.0f, 5.0f, 3.8f);osDelay(1);
                DM_motor_enable(&hcan2, 0x3);
                DM_motor_MIT_ctrl(&hcan2, 0x3, 0, 0, 0, 0, 0);osDelay(1);
                /* 状态 1=BACK 直接到位；2=FRONT 走 BACK2FRONT 过渡 */
                if (status != last_status)
                {
                    if (status == 1)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK;
                    }
                    else if (status == 2)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    }
                }
                break;

            /* ------------------------------------------------- FRONT */
            case GIMBAL_MODE_FRONT:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan2, 0x1, PITCH_FRONT_POS,   0, 150.0f, 1.0f, 1.0f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_FRONT02_POS, 0, 300.0f, 5.0f, -1.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x3, Gimbal_YawTarget(), 0, 200.0f, 0.5f, 0);osDelay(1);
                /* 状态 1=BACK 走 FRONT2BACK 过渡；0=停 */
                if (status != last_status)
                {
                    if (status == 1)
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
                Gimbal_EnableMotors();
#if GIMBAL_USE_AIM
                /* 自瞄（累加器写法）：
                 * 上位机发的是增量(delta)。收到新帧时把增量累加到 aim_acc_*，
                 * 目标 = 进 BACK 时的起点 + 累计增量。
                 * 两个轴都用 + 号累加（上位机已经把 pitch 的方向转成本机方向了）。 */
                if (data_miniPC_aim.frame_seq != aim_seq)
                {
                    aim_seq = data_miniPC_aim.frame_seq;
                    aim_acc_yaw   += data_miniPC_aim.yaw_abs;
                    aim_acc_pitch += data_miniPC_aim.pitch_abs;
                    /* 累加器也要限位：钳住目标后不能再无限累下去，
                     * 否则退出限位瞬间会猛地跳出去 */
                    if (aim_start_yaw + aim_acc_yaw > YAW_POS_MAX)
                        aim_acc_yaw = YAW_POS_MAX - aim_start_yaw;
                    else if (aim_start_yaw + aim_acc_yaw < YAW_POS_MIN)
                        aim_acc_yaw = YAW_POS_MIN - aim_start_yaw;
                    if (aim_start_pitch + aim_acc_pitch > PITCH_POS_MAX)
                        aim_acc_pitch = PITCH_POS_MAX - aim_start_pitch;
                    else if (aim_start_pitch + aim_acc_pitch < PITCH_POS_MIN)
                        aim_acc_pitch = PITCH_POS_MIN - aim_start_pitch;
                }
                if (miniPC_target_online(HAL_GetTick()))
                {
                    aim_yaw   = aim_start_yaw   + aim_acc_yaw;
                    aim_pitch = aim_start_pitch + aim_acc_pitch;
                }
                else
                {
                    /* 离线：保持当前位置，同时把起点/累加器重同步成"当前"，
                     * 这样下次上线时目标不会从旧基准跳回来 */
                    aim_yaw   = data_motor.Pit_motor_measure[2].pos;
                    aim_pitch = data_motor.Pit_motor_measure[0].pos;
                    aim_start_yaw   = aim_yaw;
                    aim_start_pitch = aim_pitch;
                    aim_acc_yaw   = 0.0f;
                    aim_acc_pitch = 0.0f;
                }

                /* ---- 调参用：假赋值目标（GIMBAL_TEST_TARGET=1 时生效）----
                 * 目标从全局变量 aim_test_yaw / aim_test_pitch 取，
                 * 可以直接用调试器/EmberProbe 实时改，不用重新烧录。
                 * 调完记得把 GIMBAL_TEST_TARGET 改回 0。 */
#if GIMBAL_TEST_TARGET
                aim_yaw   = aim_test_yaw;
                aim_pitch = aim_test_pitch;
#endif
                if (aim_yaw > YAW_POS_MAX) aim_yaw = YAW_POS_MAX;
                else if (aim_yaw < YAW_POS_MIN) aim_yaw = YAW_POS_MIN;
                if (aim_pitch > PITCH_POS_MAX) aim_pitch = PITCH_POS_MAX;
                else if (aim_pitch < PITCH_POS_MIN) aim_pitch = PITCH_POS_MIN;

                DM_motor_MIT_ctrl(&hcan2, 0x1, aim_pitch, 0, 120.0f, 2.5f, -7.4f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_BACK_POS, 0, 500.0f, 5.0f, 3.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x3, aim_yaw, 0, 50.0f, 4.0f, 0);osDelay(1);
#else
                /* 原 BACK 摇杆控制（GIMBAL_USE_AIM == 0） */
                {
#if GIMBAL_RC_SOURCE == 1
                    float off_deg = gimbal_pitch_deg;      /* DT7：自己积分的角度 */
#else
                    float off_deg = GIMBAL_RC.angle_pitch; /* VT13：VT13_read_data 里积分的 */
#endif
                    /* 限位：越界时把积分量钳回去（否则会一直累积，目标越跑越远） */
                    float lo_deg = (PITCH_POS_MIN - back_pos0) * RAD2DEG;
                    float hi_deg = (PITCH_POS_MAX - back_pos0) * RAD2DEG;
                    if (off_deg > hi_deg)
                    {
                        off_deg = hi_deg;
#if GIMBAL_RC_SOURCE == 1
                        gimbal_pitch_deg = hi_deg;
#else
                        GIMBAL_RC.angle_pitch = hi_deg;
#endif
                    }
                    else if (off_deg < lo_deg)
                    {
                        off_deg = lo_deg;
#if GIMBAL_RC_SOURCE == 1
                        gimbal_pitch_deg = lo_deg;
#else
                        GIMBAL_RC.angle_pitch = lo_deg;
#endif
                    }
                    DM_motor_MIT_ctrl(&hcan2, 0x1, back_pos0 + off_deg * DEG2RAD, 0, 500.0f, 1.0f, 1.0f);osDelay(1);
                }
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_BACK_POS, 0, 500.0f, 5.0f, 4.5f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x3, Gimbal_YawTarget(), 0, 300.0f, 0.5f, 0);osDelay(1);
#endif
                /* 吊射暂时不用（status_ammo 判断已注释） */
                // if (GIMBAL_RC.status_ammo == 1) { gimbal_mode = GIMBAL_MODE_DIAOSHE; }
                /* 状态 0 -> 停；状态 1=BACK 保持，2=FRONT 走 BACK2FRONT */
                if (status != last_status)
                {
                    if (status == 2)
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
                DM_motor_MIT_ctrl(&hcan2, 0x1, PITCH_FRONT_POS,   0, 6.0f, 1.0f, 1.0f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_FRONT02_POS, 0, 10.0f, 3.0f, -0.7f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x3, Gimbal_YawTarget(), 0, 200.0f, 0.5f, 0);osDelay(1);
                if (pos1 < B2F_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status != last_status)
                {
                    /* 过渡中改拨: 变 1=BACK -> 改走 FRONT2BACK; 变 0 -> 停 */
                    if (status == 1)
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
                DM_motor_MIT_ctrl(&hcan2, 0x1, PITCH_F2B01_POS,  0, 100.0f, 1.0f, -1.5f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_BACK_POS,   0, 50.0f, 3.0f, 0.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x3, Gimbal_YawTarget(), 0, 400.0f, 0.5f, 0);osDelay(1);
                if (pos1 > F2B_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
                else if (status != last_status)
                {
                    /* 过渡中改拨: 变 0 -> 停; 变 2=FRONT -> 走 BACK2FRONT */
                    if (status == 0)
                    {
                        gimbal_mode = GIMBAL_MODE_ZERO;
                    }
                    else if (status == 2)
                    {
                        gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    }
                }
                break;

            /* ------------------------------------------------ DIAOSHE */
            /* 吊射暂时不用：整个分支注释掉，状态机不会进到这里 */
#if 0
            case GIMBAL_MODE_DIAOSHE:
                Gimbal_EnableMotors();
                DM_motor_MIT_ctrl(&hcan2, 0x1, PITCH_DIAOSHE_POS, 0, 100.0f, 0.5f, -1.5f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x2, PITCH_BACK_POS,    0, 500.0f, 5.0f, 3.8f);osDelay(1);
                DM_motor_MIT_ctrl(&hcan2, 0x3, Gimbal_YawTarget(), 0, 400.0f, 0.5f, 0);osDelay(1);
                if (GIMBAL_RC.status_ammo != 1)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
                break;
#endif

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
