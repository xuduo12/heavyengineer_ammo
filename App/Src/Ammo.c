/**
  * @file    Ammo.c
  * @brief   发射任务: 六路摩擦轮速度环 + 拨盘(卡弹检测/退弹) + 发弹检测 + 发数补偿
  *
  * ===========================================================================
  * 硬件分配
  * ===========================================================================
  *   摩擦轮 0x201~0x206 (CAN1)，控制帧 0x200(0~3) / 0x1FF(4~5)
  *   拨盘   反馈 0x207     (CAN2)，控制帧 0x1FF 第 3 槽 (CAN2)
  *
  * ===========================================================================
  * 激活条件
  * ===========================================================================
  *   只有 status_ammo == 1 时才驱动摩擦轮与拨盘，其余状态全部停机。
  *   若改由底盘通过板间通信下发发射许可，把四处 VT13_data_rc.status_ammo
  *   换成 Link_Input_AmmoMode()（返回 0/1/2，且已叠加全部安全联锁）。
  *
  * ===========================================================================
  * 控制周期
  * ===========================================================================
  *   1ms 基准分频到 2ms（500Hz），与摩擦轮 CAN 反馈率(1kHz)匹配。
  *   注意所有"拍数"常量都按 AMMO_PERIOD_MS 折算，改动周期时要一起改。
  */
#include "Ammo.h"

#include "Link.h"
#include "VT13_rc_ctrl.h"
#include "cmsis_os.h"
#include "math.h"
#include "motor.h"
#include "remote_control.h"

/* ==========================================================================
 * 可调参数
 * ========================================================================== */
#define AMMO_PERIOD_MS        2        /* 任务实际周期(ms), 500Hz */
#define AMMO_TICK_DIV         2        /* 分频: 基准 1ms * 2 = 2ms */
#define SHOOT_FLAG_HOLD_MS    4500     /* 检测到发弹后 shoot_flag 保持为 0 的时长 */
#define MOTOR_FLT_FS_HZ       1000.0f  /* 转速滤波采样率(与 CAN 反馈率一致) */
#define AMMO_ARM_BLANK_MS     6000     /* 切到发射状态后先空转, 期间不允许发弹(ms) */
#define AMMO_DETECT_MOTOR     3        /* 发弹检测只看这一路(3 = 0x204 一级上轮) */
#define AMMO_MOTOR_NUM        6        /* 摩擦轮总数 */

/* ---- 速度环算法选择 ---- */
#define USE_PID               1        /* 1 = 使用 PID（当前采用） */
#define USE_ADRC              0        /* 1 = 改用 ADRC（需要额外包含 ADRC.h） */

#if USE_ADRC
#include "ADRC.h"
#endif
/* ---- 拨盘(0x207, CAN2) ---- */
#define TRIGGER_PID_KP        20.0f    /* 拨盘速度环 Kp */
#define TRIGGER_PID_KI        0.5f     /* 拨盘速度环 Ki */
#define TRIGGER_PID_KD        2.0f     /* 拨盘速度环 Kd */
#define TRIGGER_PID_MAX_OUT   8000.0f  /* 输出限幅 */
#define TRIGGER_PID_MAX_IOUT  3000.0f     /* 积分限幅(0 = 无积分限幅) */

#define TRIGGER_SHOOT_RPM     (-1000)  /* 正常拨弹转速(rpm, 负 = 拨弹方向) */
#define TRIGGER_BACK_RPM      (600)    /* 退弹倒转转速(rpm) */

/* 拍数阈值: 注意拍长 = AMMO_PERIOD_MS(2ms), 不是原 Status.c 的 10ms
 * 原 50 拍 @10ms = 500ms, 这里换算成 500ms / 2ms = 250 拍 */
#define TRIGGER_WAIT_TICKS    (500 / AMMO_PERIOD_MS)  /* 起转后等待 500ms 再判卡弹 */
#define TRIGGER_BACK_TICKS    (500 / AMMO_PERIOD_MS)  /* 每次退弹持续 500ms */
#define TRIGGER_STALL_RPM     (-40)    /* 转速高于此值视为卡弹 */
#define TRIGGER_STALL_TICKS   (30 / AMMO_PERIOD_MS)   /* 连续 30ms 满足才判卡弹 */
#define TRIGGER_STALL_MAX     3        /* 连续卡弹这么多次后停车保护 */

/* 弹速-转速标定表(弹速 m/s : 转速 rpm), 供调参参考 */
#if 0
//3.0:937.5 3.1:968.3 ... 16.9:5262.2
#endif

/* 六路摩擦轮基准转速(带符号, 由 ammo_set_sign 决定转向) */
static const float ammo_set_base[AMMO_MOTOR_NUM] = {5138.9f, 4984.8f, 4984.8f, 4984.8f, 4830.6f, 4830.6f};
/* 六路电机的安装方向: +1 与 base 同向, -1 反向 */
static const float ammo_set_sign[AMMO_MOTOR_NUM] = {1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f};

/* ---- 弹速补偿: 每打一发, 设定值加一步, 让弹速逐发往上走 ---- */
volatile uint8_t  ammo_comp_en        = 1;                                         /* 总开关 */
volatile float    ammo_comp_step[AMMO_MOTOR_NUM] = {-2.0f, -2.0f, -2.0f, -2.0f, -2.0f, -2.0f}; /* 每发增量 */
volatile float    ammo_comp_max[AMMO_MOTOR_NUM]  = {500.0f, 500.0f, 500.0f, 500.0f, 500.0f, 500.0f}; /* 累积上限 */
volatile uint16_t ammo_comp_window_ms = 2000;                                      /* 超时未打弹则基准复位(ms) */
volatile float    ammo_comp[AMMO_MOTOR_NUM]      = {0};                            /* 当前累积补偿量 */
static   TickType_t ammo_comp_last_tick = 0;                                       /* 上次补偿时刻 */

/* ---- 掉速检测门限 ---- */
volatile float    ammo_dip_trig_rpm    = 50.0f;  /* 掉幅超过此值判为打出一发 */
volatile float    ammo_dip_rearm_rpm   = 20.0f;  /* 掉幅回落到此值以下开始计时 */
volatile uint16_t ammo_rearm_quiet_ms  = 50;     /* 持续安静这么久后重新武装 */
volatile uint16_t ammo_min_interval_ms = 0;      /* 两发之间的最小间隔(0 = 不限制) */

/* ---- 调试: 最近一次计数的掉幅与时刻 ---- */
volatile float      ammo_dbg_dip  = 0.0f;
volatile TickType_t ammo_dbg_tick = 0;

/* ---- 转速滤波开关与参数 ---- */
volatile uint8_t motor_flt_ma_en    = 1;      /* 滑动平均使能 */
volatile uint8_t motor_flt_ma_win   = 10;     /* 滑动平均窗口长度 */
volatile uint8_t motor_flt_lp_en    = 1;      /* 一阶低通使能 */
volatile float   motor_flt_lp_fc    = 10.0f;  /* 低通截止频率(Hz) */
volatile float   motor_flt_lp_alpha = 0.0f;   /* 低通系数(由截止频率算出) */

/* ---- 速度环对象与参数 ---- */
pid_type_def  ammo_vel_pid[AMMO_MOTOR_NUM];   /* 六路速度环 PID */
#if USE_ADRC
ADRC_type_def ammo_vel_adrc[AMMO_MOTOR_NUM];  /* 六路速度环 ADRC（仅 USE_ADRC=1 时编译） */
#endif

fp32 ammo2up_PID[3]    = {1.7f, 0.007f, 0.2f};
fp32 ammo2left_PID[3]  = {1.7f, 0.007f, 0.2f};
fp32 ammo2right_PID[3] = {1.7f, 0.007f, 0.2f};
fp32 ammo1up_PID[3]    = {1.7f, 0.007f, 0.2f};
fp32 ammo1left_PID[3]  = {1.7f, 0.007f, 0.2f};
fp32 ammo1right_PID[3] = {1.7f, 0.007f, 0.2f};

#define AMMO_PID_MAX_OUT    4500.0f
#define AMMO_PID_MAX_IOUT   400.0f

float   ammo_speed_lpf[AMMO_MOTOR_NUM] = {0};   /* 滤波后的转速(控制用) */
int16_t ammo_out[AMMO_MOTOR_NUM]       = {0};   /* 速度环输出(电流) */
float   ammo_dip_peak[AMMO_MOTOR_NUM]  = {0};   /* 触发那一拍的六路掉幅(rpm) */
float   ammo_dip_max[AMMO_MOTOR_NUM]   = {0};   /* 本次使能以来六路最大掉幅(rpm) */
uint16_t ammo_drop_count = 0;                   /* 累计发弹数 */

/* ---- 内部状态 ---- */
static uint16_t   shoot_flag_last_count = 0;    /* shoot_flag 侧已处理的发弹数 */
static TickType_t shoot_flag_until      = 0;    /* shoot_flag 保持为 0 的截止时刻 */
static TickType_t detect_blank_until    = 0;    /* 空转屏蔽截止时刻 */
static TickType_t last_shot_tick        = 0;    /* 上一发时刻 */
static TickType_t rearm_quiet_since     = 0;    /* 开始安静计时的时刻 */
static uint8_t    shot_armed            = 1;    /* 是否允许下一发 */
static uint16_t   comp_shot_seen        = 0;    /* 补偿侧已处理的打弹数 */

/* ==========================================================================
 * 外部变量
 * ========================================================================== */
/* 这些是电机驱动层的全局单例：
 *   data_motor    : 全车电机反馈（motor.c 定义，CAN_motor.c 在中断里填充）
 *   data_rc       : 大疆遥控器解析结果（remote_control.c 维护）
 *   data_referee  : 裁判系统数据（referee.c 维护）
 *   VT13_data_rc  : VT13 遥控器挡位与积分量（VT13_rc_ctrl.c 维护）
 *   hcan1/hcan2   : HAL 的 CAN 句柄（can.c 定义） */
extern data_motor_t      data_motor;
extern data_rc_t         data_rc;
extern data_referee_t    data_referee;
extern VT13_data_rc_t    VT13_data_rc;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/* ==========================================================================
 * 内部函数声明
 * ========================================================================== */
static void Ammo_FilterUpdateCoeff(void);
static void Ammo_TakeDipPeak(float dip[AMMO_MOTOR_NUM]);
static void Ammo_DropDetect(const float dip[AMMO_MOTOR_NUM]);
static void Ammo_DropDetect_Arm(void);
static void Ammo_DropDetect_Reset(void);
static void Ammo_ShootFlag(void);
static void Ammo_ResetController(void);
static void Ammo_SendZero(void);
static void Ammo_TriggerUpdate(uint8_t ammo_status);

/* ==========================================================================
 * 拨盘相关状态 (0x207 反馈 / CAN2 0x1FF 控制)
 * ========================================================================== */
/* 拨盘内部状态机 */
typedef enum
{
    TRIGGER_IDLE = 0,   /* 停转 */
    TRIGGER_SHOOT,      /* 正常拨弹 */
    TRIGGER_BACK,       /* 卡弹后退弹 */
} trigger_state_e;

static pid_type_def   trigger_pid;                    /* 拨盘速度环 */
static const fp32     trigger_pid_param[3] = {TRIGGER_PID_KP, TRIGGER_PID_KI, TRIGGER_PID_KD};
static trigger_state_e trigger_state  = TRIGGER_IDLE;
static uint16_t       trigger_ticks   = 0;            /* 当前状态已运行拍数 */
static uint16_t       trigger_stall_n = 0;            /* 连续判定卡弹计数 */
static uint16_t       trigger_stall_cnt = 0;          /* 累计卡弹次数 */

/* ==========================================================================
 * 主任务
 * ========================================================================== */
void Ammo_Task(void const * argument)
{
    /* 统一 1ms 基准 + 分频: 每 AMMO_TICK_DIV 拍执行一次(250Hz) */
    uint8_t tick_div = 0;

    Ammo_FilterUpdateCoeff();

    /* ---- 速度环初始化 ---- */
    PID_init(&ammo_vel_pid[0], PID_DELTA, ammo2up_PID,    AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[1], PID_DELTA, ammo2left_PID,  AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[2], PID_DELTA, ammo2right_PID, AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[3], PID_DELTA, ammo1up_PID,    AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[4], PID_DELTA, ammo1left_PID,  AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[5], PID_DELTA, ammo1right_PID, AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT);

    /* ADRC 参数: w0, wc, b0, r, h, out_max
     * 仅在 USE_ADRC=1 时编译；当前使用 PID，这里被条件编译掉，不占 Flash。 */
#if USE_ADRC
    ADRC_Init(&ammo_vel_adrc[0], ADRC_VEL, 12.0f, 3.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[1], ADRC_VEL, 12.0f, 3.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[2], ADRC_VEL, 12.0f, 3.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[3], ADRC_VEL, 15.0f, 3.0f, 4.5f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[4], ADRC_VEL, 15.0f, 4.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[5], ADRC_VEL, 15.0f, 4.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
#endif

    /* ---- 拨盘速度环初始化 ---- */
    PID_init(&trigger_pid, PID_DELTA, trigger_pid_param,
             TRIGGER_PID_MAX_OUT, TRIGGER_PID_MAX_IOUT);

    static uint8_t last_ammo_state = 0xFF;
    static float   last_lp_fc      = -1.0f;

    while (1)
    {
        /* 1ms 基准分频: 未到 2ms 直接跳过, 保证控制逻辑严格 500Hz */
        if (++tick_div < AMMO_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        /* ---- 1. 低通截止频率被在线改动则重算系数 ---- */
        if (motor_flt_lp_fc != last_lp_fc)
        {
            last_lp_fc = motor_flt_lp_fc;
            Ammo_FilterUpdateCoeff();
        }

        /* ---- 2. 取滤波后转速与掉速峰值 ---- */
        for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
        {
            ammo_speed_lpf[i] = data_motor.Ammo_motor_measure[i].speed_lp;
        }

        float dip_peak[AMMO_MOTOR_NUM];
        Ammo_TakeDipPeak(dip_peak);

        /* ---- 3. 进入发射状态时重新武装掉速检测 ---- */
        if (VT13_data_rc.status_ammo != last_ammo_state)
        {
            last_ammo_state = VT13_data_rc.status_ammo;
            if (last_ammo_state == 1)
            {
                Ammo_DropDetect_Arm();
            }
        }

        /* ---- 4. 空转屏蔽期结束后才允许检测发弹 ---- */
        if (VT13_data_rc.status_ammo == 1 &&
            (int32_t)(xTaskGetTickCount() - detect_blank_until) >= 0)
        {
            Ammo_DropDetect(dip_peak);
        }
        else
        {
            shot_armed = 0;
        }

        Ammo_ShootFlag();

        /* ---- 5. 按发射状态输出 ---- */
        switch (VT13_data_rc.status_ammo)
        {
            case 0:   /* 停转 */
            case 2:   /* 待发(不转) */
                Ammo_ResetController();
                Ammo_SendZero();
                break;

            case 1:   /* 发射: 摩擦轮速度环 + 拨盘 */
            {
                float set_all[AMMO_MOTOR_NUM];

                /* 发数补偿: 每打一发, 设定值加一步 */
                if (ammo_comp_en)
                {
                    TickType_t now = xTaskGetTickCount();

                    /* 超时没打弹 -> 基准复位, 从头重新累计 */
                    if (ammo_comp_window_ms > 0 && ammo_comp_last_tick != 0 &&
                        (int32_t)(now - ammo_comp_last_tick) >
                        (int32_t)pdMS_TO_TICKS(ammo_comp_window_ms))
                    {
                        for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                        {
                            ammo_comp[i] = 0.0f;
                        }
                        comp_shot_seen      = ammo_drop_count;
                        ammo_comp_last_tick = 0;
                    }

                    if (comp_shot_seen != ammo_drop_count)
                    {
                        comp_shot_seen = ammo_drop_count;
                        for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                        {
                            ammo_comp[i] += ammo_comp_step[i];
                            if (ammo_comp[i] >  ammo_comp_max[i]) ammo_comp[i] =  ammo_comp_max[i];
                            if (ammo_comp[i] < -ammo_comp_max[i]) ammo_comp[i] = -ammo_comp_max[i];
                        }
                        ammo_comp_last_tick = now;
                    }
                }

                /* 目标转速 = 安装方向 * (基准 + 补偿) */
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                {
                    set_all[i] = ammo_set_sign[i] * (ammo_set_base[i] + ammo_comp[i]);
                }

                /* 速度环 */
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                {
#if USE_PID
                    ammo_out[i] = PID_calc(&ammo_vel_pid[i], ammo_speed_lpf[i], set_all[i]);
#elif USE_ADRC
                    ammo_out[i] = ADRC_Calc(&ammo_vel_adrc[i], ammo_speed_lpf[i], set_all[i], 0);
#endif
                }

                DJ_124_ctrl(&hcan1, 0x200, ammo_out[0], ammo_out[1], ammo_out[2], ammo_out[3]); /* 0-3 */
                DJ_124_ctrl(&hcan1, 0x1FF, ammo_out[4], ammo_out[5], 0, 0);                    /* 4-5 */
            }
            break;

            default:
                Ammo_ResetController();
                Ammo_SendZero();
                break;
        }

        /* ---- 6. 拨盘: 卡弹检测 / 退弹, 只有 status_ammo == 1 时激活 ---- */
        Ammo_TriggerUpdate(VT13_data_rc.status_ammo);

        osDelay(1);   /* 1ms 基准, 由 tick_div 分频到 4ms */
    }
}

/* ==========================================================================
 * 拨盘控制: 正常拨弹 + 卡弹检测 + 退弹 + 连续卡弹停车保护
 *
 * 反馈 data_motor.Trigger_motor_measure (0x207, CAN2)
 * 控制 CAN2 的 0x1FF 第 3 槽
 * ========================================================================== */
static void Ammo_TriggerUpdate(uint8_t ammo_status)
{
    int16_t out = 0;

    /* 非发射状态: 立即停转并复位状态机 */
    if (ammo_status != 1)
    {
        PID_clear(&trigger_pid);
        trigger_state    = TRIGGER_IDLE;
        trigger_ticks    = 0;
        trigger_stall_n  = 0;
        trigger_stall_cnt = 0;
        DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, 0, 0);
        return;
    }

    /* 每个周期只推进一拍, 周期 = AMMO_PERIOD_MS */
    const float rpm = (float)data_motor.Trigger_motor_measure.speed_rpm;

    switch (trigger_state)
    {
        /* ---------------- 停转 ---------------- */
        case TRIGGER_IDLE:
            PID_clear(&trigger_pid);
            out = 0;
            /* 处于发射状态则立即开始拨弹 */
            trigger_ticks     = 0;
            trigger_stall_n   = 0;
            trigger_stall_cnt = 0;
            PID_clear(&trigger_pid);
            trigger_state = TRIGGER_SHOOT;
            break;

        /* ---------------- 正常拨弹 ---------------- */
        case TRIGGER_SHOOT:
            out = (int16_t)PID_calc(&trigger_pid, rpm, (float)TRIGGER_SHOOT_RPM);
            trigger_ticks++;

            /* 起转后等待 WAIT_TICKS 拍再判卡弹, 避免启动瞬间误判 */
            if (trigger_ticks > TRIGGER_WAIT_TICKS)
            {
                if (rpm > (float)TRIGGER_STALL_RPM)
                {
                    /* 转速没能拉起来 -> 可能卡弹, 需要连续满足才确认 */
                    trigger_stall_n++;
                    if (trigger_stall_n >= TRIGGER_STALL_TICKS)
                    {
                        trigger_ticks   = 0;
                        trigger_stall_n = 0;
                        trigger_state   = TRIGGER_BACK;   /* 进入退弹 */
                    }
                }
                else
                {
                    trigger_stall_n = 0;                  /* 转速正常, 打断判定 */
                }
            }
            break;

        /* ---------------- 退弹倒转 ---------------- */
        case TRIGGER_BACK:
            out = (int16_t)PID_calc(&trigger_pid, rpm, (float)TRIGGER_BACK_RPM);
            trigger_ticks++;

            if (trigger_ticks >= TRIGGER_BACK_TICKS)
            {
                trigger_ticks   = 0;
                trigger_stall_n = 0;
                trigger_stall_cnt++;

                if (trigger_stall_cnt >= TRIGGER_STALL_MAX)
                {
                    /* 连续多次卡弹: 停车保护, 避免来回顶弹 */
                    trigger_stall_cnt = 0;
                    trigger_state     = TRIGGER_IDLE;
                }
                else
                {
                    trigger_state = TRIGGER_SHOOT;        /* 回到正常拨弹 */
                }
            }
            break;

        default:
            trigger_state = TRIGGER_IDLE;
            out = 0;
            break;
    }

    /* 第 3 槽对应 0x207 */
    DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, out, 0);
}

/* ==========================================================================
 * 辅助: 清控制器 / 发零电流
 * ========================================================================== */
/**
  * @brief 清空六路速度环的所有中间量并发零电流
  * @note  停机、切挡、重新进入发射状态时调用，避免上一次的积分残留导致
  *        起步瞬间猛冲。
  */
static void Ammo_ResetController(void)
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
#if USE_ADRC
        ADRC_Reset(&ammo_vel_adrc[i]);
#endif
        PID_clear(&ammo_vel_pid[i]);
        ammo_out[i] = 0;
    }
    Ammo_DropDetect_Reset();
}

/**
  * @brief 给六路摩擦轮发零电流
  * @note  0x200 控 0~3 号，0x1FF 控 4~5 号（同一组帧的槽位 0/1）。
  */
static void Ammo_SendZero(void)
{
    DJ_124_ctrl(&hcan1, 0x200, 0, 0, 0, 0); /* 摩擦轮 0~3 */
    DJ_124_ctrl(&hcan1, 0x1FF, 0, 0, 0, 0); /* 摩擦轮 4~5 */
}

/* ==========================================================================
 * 低通系数重算
 * ========================================================================== */
static void Ammo_FilterUpdateCoeff(void)
{
    float fc = motor_flt_lp_fc;

    if (fc <= 0.0f || fc > MOTOR_FLT_FS_HZ * 0.5f)
    {
        motor_flt_lp_alpha = 1.0f;   /* 截止频率非法 -> 直通 */
    }
    else
    {
        motor_flt_lp_alpha = 1.0f - expf(-2.0f * 3.14159265f * fc / MOTOR_FLT_FS_HZ);
    }
}

/* ==========================================================================
 * 发射许可标志（本板内部使用，也是对外上报的"拨盘是否允许拨弹"）
 *
 * ammo_shoot_flag = 0 -> 拨盘停转, 1 -> 允许打弹
 *   status_gimbal == 2 : 空转期内恒 0; 检测到发弹后置 0 并保持 SHOOT_FLAG_HOLD_MS
 *   status_gimbal == 1 : 恒 1
 *   status_gimbal == 0 : 恒 0
 *
 * 说明：旧框架把这个标志塞进 data_g2c_gimbal.g2c_info_shoot_flag 再经老
 * c2c 发给底盘。重构后板间只走 32 字节反馈帧，而这个标志没有对应的协议
 * 字段，因此改为本模块内部的静态变量。若底盘确实需要这个信息，正确做法是
 * 在 LinkProtocol.h 的反馈帧里增加一个字段（例如复用 byte 3 的 fault 高位），
 * 而不是把旧结构体恢复回来。
 * ========================================================================== */
static uint8_t ammo_shoot_flag = 0;

static void Ammo_ShootFlag(void)
{
    if (VT13_data_rc.status_gimbal == 2)
    {
        TickType_t now = xTaskGetTickCount();

        /* 起轮空转期: 拨盘停转, 不准打弹 */
        if (VT13_data_rc.status_ammo == 1 && (int32_t)(now - detect_blank_until) < 0)
        {
            ammo_shoot_flag = 0;
            return;
        }

        if (ammo_drop_count != shoot_flag_last_count)
        {
            shoot_flag_last_count = ammo_drop_count;
            shoot_flag_until = now + pdMS_TO_TICKS(SHOOT_FLAG_HOLD_MS);
        }

        ammo_shoot_flag = ((int32_t)(now - shoot_flag_until) < 0) ? 0 : 1;
    }
    else if (VT13_data_rc.status_gimbal == 1)
    {
        shoot_flag_until = 0;
        ammo_shoot_flag = 1;
    }
    else /* status_gimbal == 0 */
    {
        shoot_flag_until = 0;
        ammo_shoot_flag = 0;
    }
}

/* ==========================================================================
 * 掉速峰值取走(读后清零)
 * ========================================================================== */
static void Ammo_TakeDipPeak(float dip[AMMO_MOTOR_NUM])
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        dip[i] = data_motor.Ammo_motor_measure[i].speed_dip_peak;
        data_motor.Ammo_motor_measure[i].speed_dip_peak = 0.0f;
    }
}

/* ==========================================================================
 * 发弹检测: 只看 AMMO_DETECT_MOTOR 一路, 带滞回防止一发算两次
 * ========================================================================== */
static void Ammo_DropDetect(const float dip[AMMO_MOTOR_NUM])
{
    TickType_t now = xTaskGetTickCount();
    float      d   = dip[AMMO_DETECT_MOTOR];

    if (d > ammo_dip_max[AMMO_DETECT_MOTOR])
    {
        ammo_dip_max[AMMO_DETECT_MOTOR] = d;
    }

    if (shot_armed)
    {
        if (d > ammo_dip_trig_rpm)
        {
            /* 检查最小间隔 */
            uint8_t allow = 1;
            if (ammo_min_interval_ms > 0 &&
                (int32_t)(now - last_shot_tick) < (int32_t)pdMS_TO_TICKS(ammo_min_interval_ms))
            {
                allow = 0;
            }

            if (allow)
            {
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                {
                    ammo_dip_peak[i] = dip[i];
                }
                ammo_drop_count++;
                last_shot_tick = now;
                ammo_dbg_dip   = d;
                ammo_dbg_tick  = now;
            }

            /* 无论是否记账都先解除武装, 等掉幅回落 */
            shot_armed        = 0;
            rearm_quiet_since = 0;
        }
    }
    else
    {
        /* 解除武装期间也记录峰值, 便于分析"第二拍"来源 */
        if (d > ammo_dip_max[AMMO_DETECT_MOTOR] && d > ammo_dbg_dip)
        {
            ammo_dbg_dip = d;
        }

        /* 掉幅回落到 rearm 门限以下并持续 quiet 时间 -> 重新武装 */
        if (d > ammo_dip_rearm_rpm)
        {
            rearm_quiet_since = 0;
        }
        else if (rearm_quiet_since == 0)
        {
            rearm_quiet_since = now;
        }
        else if ((int32_t)(now - rearm_quiet_since) >= (int32_t)pdMS_TO_TICKS(ammo_rearm_quiet_ms))
        {
            shot_armed = 1;
        }
    }
}

/* ==========================================================================
 * 进入发射状态: 清记录 + 起轮屏蔽
 * ========================================================================== */
static void Ammo_DropDetect_Arm(void)
{
    detect_blank_until = xTaskGetTickCount() + pdMS_TO_TICKS(AMMO_ARM_BLANK_MS);

    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        ammo_dip_peak[i] = 0.0f;
        ammo_dip_max[i]  = 0.0f;
        data_motor.Ammo_motor_measure[i].speed_dip_peak = 0.0f;
    }

    shot_armed        = 1;
    rearm_quiet_since = 0;
    last_shot_tick    = 0;
    ammo_dbg_dip      = 0.0f;
    ammo_dbg_tick     = 0;
}

/* ==========================================================================
 * 停机: 清掉所有发弹记录
 * ========================================================================== */
static void Ammo_DropDetect_Reset(void)
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        ammo_dip_peak[i] = 0.0f;
        data_motor.Ammo_motor_measure[i].speed_dip_peak = 0.0f;
    }

    ammo_drop_count = 0;

    shoot_flag_last_count = 0;
    shoot_flag_until      = 0;
    shot_armed            = 1;
    rearm_quiet_since     = 0;
    last_shot_tick        = 0;
}
