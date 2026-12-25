/**
  * @file    Gimbal.c
  * @brief   云台三电机（DM）位置模式任务：六状态机 + BACK 自瞄控制
  *
  * 电机映射（均挂 CAN2，MIT 模式，pos 单位弧度）：
  *   0x1 -> Pit_motor_measure[0]  俯仰主驱动（自瞄 pitch 轴）
  *   0x2 -> Pit_motor_measure[1]  俯仰从驱动（固定到 PITCH_BACK_POS 等档位角）
  *   0x3 -> Pit_motor_measure[2]  Yaw（自瞄 yaw 轴 / 摇杆积分）
  *   注：0x2 位置用 pos1 表示，用于过渡态到位判定。
  *
  * 模式来源：GIMBAL_RC.status_gimbal（DT7 或 VT13，由 Gimbal.h 的 GIMBAL_RC_SOURCE 决定）
  *   0 = 停(ZERO)   1 = 后向(BACK)   2 = 前向(FRONT)
  *
  * 主循环：1ms 基准 + 4 分频 = 4ms 一拍。每次 MIT 发送后固定 osDelay(1)，
  *         状态机内延时时序保持与调参实测时一致。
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
 * 机械限位与目标位置（弧度）
 * ========================================================================== */
#define PITCH_POS_MIN     0.27829f      /* 0x1 位置下限 */
#define PITCH_POS_MAX     1.32734f      /* 0x1 位置上限 */
#define YAW_POS_MIN       (-0.87377f)   /* 0x3 右侧极限 */
#define YAW_POS_MAX       0.83524f      /* 0x3 左侧极限 */

#define PITCH_FRONT_POS    (-0.01048f)  /* FRONT / BACK2FRONT 的 0x1 目标 */
#define PITCH_FRONT02_POS  (-0.00858f)  /* FRONT / BACK2FRONT 的 0x2 目标 */
#define PITCH_BACK_POS     1.25f        /* 0x2 后向档位固定目标 */
#define PITCH_F2B01_POS    1.15988f     /* FRONT2BACK 的 0x1 目标 */
#define PITCH_DIAOSHE_POS  0.27829f     /* 吊射 0x1 目标（暂未启用） */

/* 过渡态到位判定门限（看 0x2 电机位置） */
#define F2B_DONE_POS      1.1f          /* FRONT2BACK: pos1 > 1.1 即到达 BACK */
#define B2F_DONE_POS      0.01f         /* BACK2FRONT: pos1 < 0.01 即到达 FRONT */

/* ==========================================================================
 * 自瞄参数与节拍（yaw 用固定宏；pitch 的 KP/KD 为下方 volatile 变量，可在线调）
 * ========================================================================== */
#define GIMBAL_TICK_DIV   4           /* 1ms 基准 4 分频 = 4ms 周期 */
#define AIM_PERIOD_S      (GIMBAL_TICK_DIV * 0.001f)
#define MIT_TORQ_SAFE_MAX 9.8f        /* DM MIT 力矩编码 ±10 Nm，留余量防 uint 溢出 */

#define AIM_PITCH_GRAV    (-7.5f)     /* 0x1 重力补偿前馈(Nm) */
#define AIM_YAW_KP        120.0f
#define AIM_YAW_KD         1.5f
#define AIM_YAW_SIGN       1.0f       /* 绝对角方向系数（编码器坐标为正；反相则改 -1） */
#define AIM_PITCH_SIGN     1.0f
#define AIM_FADE_MS        250u       /* 进 BACK 平滑过渡时长(ms)，0 为关闭 */

#define DEG2RAD           (3.14159265f / 180.0f)
#define RAD2DEG           (180.0f / 3.14159265f)
#define CLAMP(v, lo, hi)  ((v) > (hi) ? (hi) : ((v) < (lo) ? (lo) : (v)))

/* ==========================================================================
 * 外部数据 / 全局调试与在线调参量（volatile 均可用 EmberProbe 在线修改）
 * ========================================================================== */
extern data_motor_t data_motor;
extern data_rc_t    data_rc;

gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;

#if GIMBAL_USE_AIM
float aim_yaw, aim_pitch;                  /* 本拍下发的自瞄目标（rad） */
float aim_start_yaw, aim_start_pitch;      /* 进 BACK 时的电机角（rad），调试用 */
float aim_acc_yaw, aim_acc_pitch;          /* 目标相对起点的偏移（rad），调试用 */

volatile float aim_pitch_kp       = 250.0f; /* pitch 位置环 KP */
volatile float aim_pitch_kd       = 4.4f;   /* pitch 位置环 KD */
volatile float aim_pitch_int_ki   = 40.0f;  /* 积分力矩前馈增益 Nm/(rad·s)，0 为关闭 */
volatile float aim_pitch_int_min  = -2.2f;  /* 积分输出下限(Nm)，负向须避开 GRAV+int≈-10 饱和 */
volatile float aim_pitch_int_max  = 3.5f;   /* 积分输出上限(Nm) */
volatile float aim_pitch_int_gate = 0.03f;  /* 条件积分误差门限(rad)，超门限冻结防过冲 */
volatile float aim_pitch_int_out  = 0.0f;   /* 当前积分前馈输出(Nm)，非 BACK 自动清零 */

volatile float aim_yaw_vel_ff_gain = 0.7f;  /* yaw 速度前馈比例，0 为关闭 */
volatile float aim_yaw_vel_ff      = 0.0f;  /* 当前 yaw 速度前馈(rad/s)，调试用 */
static uint32_t fade_t0_ms         = 0;     /* 本次进入 BACK 的时刻 */
static float fade_from_yaw, fade_from_pitch; /* 进 BACK 瞬间的编码器角 */
#endif

/* 调参假目标（GIMBAL_TEST_TARGET=1 时生效，可用 EmberProbe 在线改） */
float aim_test_yaw   = 0.40f;
float aim_test_pitch = 1.30f;

/* ---- 摇杆 / 零点状态 ---- */
static float   yaw_pos0     = 0.0f;        /* yaw 零点对应的电机位置（rad） */
static uint8_t yaw_inited   = 0;           /* 是否已记录过零点 */
#if GIMBAL_RC_SOURCE == 1
static float   gimbal_yaw_deg   = 0.0f;    /* DT7 自积分 yaw 偏移（度） */
static float   gimbal_pitch_deg = 0.0f;    /* DT7 自积分 pitch 偏移（度） */
#endif
#if !GIMBAL_USE_AIM
static float   back_pos0    = 0.0f;        /* 摇杆 BACK 模式的电机基准（rad） */
#endif

/* ==========================================================================
 * 电机发送辅助
 * ========================================================================== */

/** @brief 发 MIT 控制并延时 1ms（vel/torq 均限幅在编码量程内） */
static void MitCtrlVel(uint16_t id, float pos, float vel, float kp, float kd, float torq)
{
    DM_motor_MIT_ctrl(&hcan2, id, pos, CLAMP(vel, -20.0f, 20.0f), kp, kd,
                      CLAMP(torq, -MIT_TORQ_SAFE_MAX, MIT_TORQ_SAFE_MAX));
    osDelay(1);
}
static void MitCtrl(uint16_t id, float pos, float kp, float kd, float torq)
{
    MitCtrlVel(id, pos, 0.0f, kp, kd, torq);
}

/** @brief 上报电机无故障时使能三路（有故障的电机跳过） */
static void Gimbal_EnableMotors(void)
{
    if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan2, 0x1);
    if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan2, 0x2);
    if (data_motor.Pit_motor_measure[2].err == 0) DM_motor_enable(&hcan2, 0x3);
}

/* ==========================================================================
 * 摇杆角度与 Yaw 手动目标
 * ========================================================================== */

#if GIMBAL_RC_SOURCE == 1
/** @brief DT7：按 ch 自积分摇杆角度偏移（每 4ms 一次）。ch[3]=pitch, ch[2]=yaw */
static void Gimbal_RcIntegrate(void)
{
    const RC_ctrl_t *rc = data_rc.RC_ctrl;
    if (!rc)
        return;
    gimbal_pitch_deg -= rc->rc.ch[3] / 1200.0f;   /* 上推变小 */
    gimbal_yaw_deg   -= rc->rc.ch[2] / 1200.0f;
}
#endif

/* 统一按当前数据源读写积分偏移（度），屏蔽 DT7 / VT13 差异 */
#if !GIMBAL_USE_AIM
static float PitchStickDeg(void)
{
#if GIMBAL_RC_SOURCE == 1
    return gimbal_pitch_deg;
#else
    return GIMBAL_RC.angle_pitch;
#endif
}
static void SetPitchStickDeg(float deg)
{
#if GIMBAL_RC_SOURCE == 1
    gimbal_pitch_deg = deg;
#else
    GIMBAL_RC.angle_pitch = deg;
#endif
}
#endif
static float YawStickDeg(void)
{
#if GIMBAL_RC_SOURCE == 1
    return gimbal_yaw_deg;
#else
    return GIMBAL_RC.angle_yaw;
#endif
}
static void SetYawStickDeg(float deg)
{
#if GIMBAL_RC_SOURCE == 1
    gimbal_yaw_deg = deg;
#else
    GIMBAL_RC.angle_yaw = deg;
#endif
}

/** @brief 首次进入时以当前 yaw 电机位置作为零点（正对角度） */
static void Gimbal_YawZeroInit(void)
{
    if (!yaw_inited)
    {
        yaw_pos0   = data_motor.Pit_motor_measure[2].pos;
        yaw_inited = 1;
        GIMBAL_RC.angle_yaw = 0.0f;
    }
}

/** @brief 手动（摇杆）Yaw 目标 = 零点 + 摇杆积分偏移，越界时把积分量钳回限位内 */
static float Gimbal_YawTarget(void)
{
    Gimbal_YawZeroInit();
    float target = yaw_pos0 + YawStickDeg() * DEG2RAD;
    if (target > YAW_POS_MAX || target < YAW_POS_MIN)
    {
        target = CLAMP(target, YAW_POS_MIN, YAW_POS_MAX);
        SetYawStickDeg((target - yaw_pos0) * RAD2DEG);   /* 越界时回写钳位值，防积分饱和 */
    }
    return target;
}

/* ==========================================================================
 * 模式切换瞬间处理 / 自瞄目标计算 / 状态上报
 * ========================================================================== */

/** @brief 模式切换沿：进 BACK 记录起点基准；任何模式切换都把 yaw 目标归 0 */
static void Gimbal_OnModeChanged(gimbal_mode_e prev_mode)
{
#if GIMBAL_USE_AIM
    if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
    {
        aim_start_yaw   = fade_from_yaw   = data_motor.Pit_motor_measure[2].pos;
        aim_start_pitch = fade_from_pitch = data_motor.Pit_motor_measure[0].pos;
        fade_t0_ms      = HAL_GetTick();
        aim_acc_yaw     = 0.0f;
        aim_acc_pitch   = 0.0f;
    }
#else
    if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
    {
        back_pos0 = data_motor.Pit_motor_measure[0].pos;
        SetPitchStickDeg(0.0f);
    }
#endif

    yaw_pos0    = 0.0f;      /* 目标 = 0 弧度 */
    yaw_inited  = 1;         /* 防止 YawZeroInit 覆盖回当前位置 */
    GIMBAL_RC.angle_yaw = 0.0f;
    SetYawStickDeg(0.0f);
}

#if GIMBAL_USE_AIM
/** @brief 自瞄目标更新（绝对角直取；离线跟随编码器角；统一软限位） */
static void Gimbal_AimUpdate(void)
{
    if (miniPC_target_online(HAL_GetTick()))
    {
        aim_yaw   = AIM_YAW_SIGN   * data_miniPC_aim.yaw_abs;
        aim_pitch = AIM_PITCH_SIGN * data_miniPC_aim.pitch_abs;
    }
    else
    {
        aim_yaw   = data_motor.Pit_motor_measure[2].pos;
        aim_pitch = data_motor.Pit_motor_measure[0].pos;
    }

    /* 进 BACK 短时平滑过渡：从当前编码器角平滑过渡到目标，避免手拨切入猛冲 */
    if (AIM_FADE_MS > 0)
    {
        uint32_t el = HAL_GetTick() - fade_t0_ms;
        if (el < AIM_FADE_MS)
        {
            float u = (float)el / (float)AIM_FADE_MS;
            float w = u * u * (3.0f - 2.0f * u);   /* smoothstep，两端零速 */
            aim_yaw   = fade_from_yaw   * (1.0f - w) + aim_yaw   * w;
            aim_pitch = fade_from_pitch * (1.0f - w) + aim_pitch * w;
        }
    }

#if GIMBAL_TEST_TARGET
    aim_yaw   = aim_test_yaw;
    aim_pitch = aim_test_pitch;
#endif
    aim_yaw   = CLAMP(aim_yaw,   YAW_POS_MIN,   YAW_POS_MAX);
    aim_pitch = CLAMP(aim_pitch, PITCH_POS_MIN, PITCH_POS_MAX);

    aim_acc_yaw   = aim_yaw   - aim_start_yaw;   /* 仅调试参考 */
    aim_acc_pitch = aim_pitch - aim_start_pitch;
}

/** @brief pitch 积分力矩前馈：门限内积分并限幅，超门限冻结 */
static float PitchIntTorqUpdate(float err)
{
    if (err > -aim_pitch_int_gate && err < aim_pitch_int_gate)
        aim_pitch_int_out += aim_pitch_int_ki * err * AIM_PERIOD_S;
    return CLAMP(aim_pitch_int_out, aim_pitch_int_min, aim_pitch_int_max);
}

/** @brief yaw 目标速度前馈（一阶低通滤波目标微分，抑制位置环对运动的制动滞后） */
static float YawVelFeedforward(float target)
{
    static float prev_target = 0.0f, lp = 0.0f;
    static uint32_t last_ms = 0;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_ms) > 20u) { prev_target = target; lp = 0.0f; } /* 重入 BACK 复位微分状态 */
    last_ms = now;

    float raw = (target - prev_target) / AIM_PERIOD_S;
    prev_target = target;
    lp += 0.12f * (raw - lp);                       /* α=0.12，截止约 5 Hz */
    aim_yaw_vel_ff = CLAMP(lp * aim_yaw_vel_ff_gain, -8.0f, 8.0f);
    return aim_yaw_vel_ff;
}
#endif

/** @brief 向自瞄上位机上报编码器真实角度（rad）及就绪/故障状态 */
static void Gimbal_ReportAimState(void)
{
    uint8_t st = (gimbal_mode != GIMBAL_MODE_ZERO) ? UART_MINIPC_ST_READY : 0;
    uint8_t flt = UART_MINIPC_FAULT_NONE;

    /* DM 反馈 byte0 高 4 位为状态码：0/1 为失能/正常使能，>1 才是故障码 */
    if (data_motor.Pit_motor_measure[0].err > 1 ||
        data_motor.Pit_motor_measure[1].err > 1 ||
        data_motor.Pit_motor_measure[2].err > 1)
    {
        st  |= UART_MINIPC_ST_FAULT;
        flt  = UART_MINIPC_FAULT_OTHER;
    }
    miniPC_set_state(data_motor.Pit_motor_measure[2].pos,   /* yaw 0x3 */
                     data_motor.Pit_motor_measure[0].pos,   /* pitch 0x1 */
                     st, flt);
}

/* ==========================================================================
 * 主任务
 * ========================================================================== */
void Gimbal_Task(void const * argument)
{
    static uint8_t       last_status = 0;                 /* 上一拍 status_gimbal */
    static gimbal_mode_e prev_mode   = GIMBAL_MODE_ZERO;  /* 上一拍模式 */

    /* 上电先使能三路（顺序保持 1 -> 2 -> 3） */
    DM_motor_enable(&hcan2, 0x1); osDelay(1);
    DM_motor_enable(&hcan2, 0x2); osDelay(1);
    DM_motor_enable(&hcan2, 0x3); osDelay(1);
    uint8_t tick_div = 0;

    while (1)
    {
        if (++tick_div < GIMBAL_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        uint8_t status = GIMBAL_RC.status_gimbal;         /* 0=停 1=BACK 2=FRONT */
        float   pos1   = data_motor.Pit_motor_measure[1].pos;

#if GIMBAL_RC_SOURCE == 1
        Gimbal_RcIntegrate();
#endif
        if (gimbal_mode != prev_mode)
            Gimbal_OnModeChanged(prev_mode);
        prev_mode = gimbal_mode;

        Gimbal_ReportAimState();

#if GIMBAL_USE_AIM
        if (gimbal_mode != GIMBAL_MODE_BACK)
            aim_pitch_int_out = 0.0f;   /* 非自瞄态清零积分前馈 */
#endif

        /* 状态机：0x1 / 0x2 / 0x3 目标位置(rad)、kp、kd、torq 均与实测一致 */
        switch (gimbal_mode)
        {
            /* 停机：0x1、0x3 出力 0，0x2 拉在 PITCH_BACK_POS；拨杆 1 直接进 BACK，2 走 BACK2FRONT */
            case GIMBAL_MODE_ZERO:
                DM_motor_enable(&hcan2, 0x1);
                MitCtrl(0x1, 0.0f,            0.0f,   0.0f, 0.0f);
                DM_motor_enable(&hcan2, 0x2);
                MitCtrl(0x2, PITCH_BACK_POS,  500.0f, 5.0f, 3.8f);
                DM_motor_enable(&hcan2, 0x3);
                MitCtrl(0x3, 0.0f,            0.0f,   0.0f, 0.0f);
                if (status != last_status)
                {
                    if (status == 1)      gimbal_mode = GIMBAL_MODE_BACK;
                    else if (status == 2) gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
                break;

            /* 前向：拨杆 1 走 FRONT2BACK，0 回 ZERO */
            case GIMBAL_MODE_FRONT:
                Gimbal_EnableMotors();
                MitCtrl(0x1, PITCH_FRONT_POS,   150.0f, 1.0f, 1.0f);
                MitCtrl(0x2, PITCH_FRONT02_POS, 300.0f, 5.0f, -1.8f);
                MitCtrl(0x3, Gimbal_YawTarget(), 200.0f, 0.5f, 0.0f);
                if (status != last_status)
                {
                    if (status == 1)      gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    else if (status == 0) gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* 后向：自瞄（默认）或摇杆 pitch；拨杆 2 走 BACK2FRONT，0 回 ZERO */
            case GIMBAL_MODE_BACK:
                Gimbal_EnableMotors();
#if GIMBAL_USE_AIM
                Gimbal_AimUpdate();
                MitCtrl(0x1, aim_pitch,         aim_pitch_kp, aim_pitch_kd,
                        AIM_PITCH_GRAV + PitchIntTorqUpdate(aim_pitch - data_motor.Pit_motor_measure[0].pos));
                MitCtrl(0x2, PITCH_BACK_POS,    500.0f, 5.0f, 3.8f);
                MitCtrlVel(0x3, aim_yaw,        YawVelFeedforward(aim_yaw),
                        AIM_YAW_KP, AIM_YAW_KD, 0.0f);
#else
                {
                    float off_deg = PitchStickDeg();
                    float lo_deg  = (PITCH_POS_MIN - back_pos0) * RAD2DEG;
                    float hi_deg  = (PITCH_POS_MAX - back_pos0) * RAD2DEG;
                    off_deg = CLAMP(off_deg, lo_deg, hi_deg);
                    SetPitchStickDeg(off_deg);   /* 钳回积分量，防止无限累积 */
                    MitCtrl(0x1, back_pos0 + off_deg * DEG2RAD, 500.0f, 1.0f, 1.0f);
                }
                MitCtrl(0x2, PITCH_BACK_POS,     500.0f, 5.0f, 4.5f);
                MitCtrl(0x3, Gimbal_YawTarget(), 300.0f, 0.5f, 0.0f);
#endif
                /* 吊射暂未启用 */
                if (status != last_status)
                {
                    if (status == 2)      gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    else if (status == 0) gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* BACK -> FRONT 过渡：pos1 < B2F_DONE_POS 完成 */
            case GIMBAL_MODE_BACK2FRONT:
                Gimbal_EnableMotors();
                MitCtrl(0x1, PITCH_FRONT_POS,   6.0f, 1.0f, 1.0f);
                MitCtrl(0x2, PITCH_FRONT02_POS, 10.0f, 3.0f, -0.7f);
                MitCtrl(0x3, Gimbal_YawTarget(), 200.0f, 0.5f, 0.0f);
                if (pos1 < B2F_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status != last_status)
                {
                    if (status == 1)      gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    else if (status == 0) gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* FRONT -> BACK 过渡：pos1 > F2B_DONE_POS 完成 */
            case GIMBAL_MODE_FRONT2BACK:
                Gimbal_EnableMotors();
                MitCtrl(0x1, PITCH_F2B01_POS,   100.0f, 1.0f, -1.5f);
                MitCtrl(0x2, PITCH_BACK_POS,     50.0f, 3.0f, 0.8f);
                MitCtrl(0x3, Gimbal_YawTarget(), 400.0f, 0.5f, 0.0f);
                if (pos1 > F2B_DONE_POS)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
                else if (status != last_status)
                {
                    if (status == 0)      gimbal_mode = GIMBAL_MODE_ZERO;
                    else if (status == 2) gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
                break;

            default:
                gimbal_mode = GIMBAL_MODE_ZERO;
                break;
        }

        if (status != last_status)
            last_status = status;

        osDelay(1);   /* 与分频配合形成 4ms 周期 */
    }
}
