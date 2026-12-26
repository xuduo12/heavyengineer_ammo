/**
  * @file    Ammo.c
  * @brief   发射任务：6 路摩擦轮速度闭环 + 拨盘（正常拨弹/卡弹退弹）+ 发弹计数与转速补偿
  *
  * --------------------------------------------------------------------------
  * 一、硬件怎么接、CAN 帧怎么发
  * --------------------------------------------------------------------------
  * 摩擦轮（共 6 个，M3508 类电机，反馈 ID 0x201~0x206，挂在 CAN1）：
  *   数组下标 i   电机反馈 ID   PID 参数名前缀    所属控制帧与槽位(CAN1)
  *     [0]        0x201        ammo2up           0x200 第 1 槽
  *     [1]        0x202        ammo2left         0x200 第 2 槽
  *     [2]        0x203        ammo2right        0x200 第 3 槽
  *     [3]        0x204        ammo1up           0x200 第 4 槽   ← 发弹检测看这一路
  *     [4]        0x205        ammo1left         0x1FF 第 1 槽
  *     [5]        0x206        ammo1right        0x1FF 第 2 槽
  * 注：DJ_124_ctrl 一帧发 4 个槽，所以 [0..3] 走 0x200，[4..5] 走 0x1FF 的前两槽。
  *
  * 拨盘（1 个电机，拨弹用的转盘，反馈 ID 0x207，挂在 CAN2）：
  *   控制走 CAN2 的 0x1FF 第 3 槽，见 DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, out, 0)。
  *
  * --------------------------------------------------------------------------
  * 二、发射是怎么工作的（看这一段就能懂流程）
  * --------------------------------------------------------------------------
  * 遥控器给出发射状态 GIMBAL_RC.status_ammo（定义在 Gimbal.h 的 GIMBAL_RC）：
  *   0 = 停转     -> 摩擦轮、拨盘全部发 0 电流，PID/ADRC 清零
  *   2 = 起轮/待发 -> 代码里目前与 0 相同（不转）；拨轮 2 挡位的逻辑未启用
  *   1 = 发射     -> 摩擦轮先转到各自设定转速；前 2 秒（TRIGGER_DELAY_START_MS）拨盘不转，
 *                   满 2 秒摩擦轮起转后，拨盘才按 TRIGGER_SHOOT_RPM（-500 rpm）正转拨弹
  *
  * 发弹检测原理：弹丸经过摩擦轮瞬间会把轮子转速拉低一点（"掉速"）。
  *   CAN 中断里实时算"滤波转速 - 原始转速"的差值峰值，本任务每拍读取；
  *   掉幅超过 ammo_dip_trig_rpm 记为"打出一发"，并且要等掉幅回落一段时间后
  *   才重新允许计数（滞回防抖，避免一发被数成两发）。
  *
  * 转速补偿：摩擦轮连续射击会因发热等原因导致弹速变化，每打一发给设定转速加
  *   ammo_comp_step（默认 -2 rpm），超过 ammo_comp_window_ms 没打弹则补偿清零重来。
  */
#include "Ammo.h"
#include "chassis.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "VT13_rc_ctrl.h"
#include "Gimbal.h"      /* GIMBAL_RC 遥控器数据源宏（status_ammo / status_gimbal） */
#include "math.h"
#include "ADRC.h"

/* ==========================================================================
 * ★★★ 日常改参数只看这一块：拨盘速度 + 摩擦轮速度 ★★★
 * ========================================================================== */

/* ---- 1. 拨盘转速（rpm，直接填带符号数：负值 = 正常拨弹方向）---- */
#define TRIGGER_SHOOT_RPM     (-500)  /* 正常拨弹目标转速（rpm） */
#define TRIGGER_BACK_RPM      (500)    /* 卡弹后退弹的倒转目标转速（rpm） */
#define TRIGGER_DELAY_START_MS (4000)  /* 进入发射状态后，摩擦轮先转这么久(ms)，拨盘才开始转 */

/* ---- 2. 摩擦轮基准转速（rpm，填正数！转向正负由下面的 _SIGN 宏决定）----
 * 命名与下方 PID 参数数组 ammo2up_PID / ammo1up_PID 等完全一一对应：
 *   ammo2up -> [0](0x201)   ammo2left -> [1](0x202)   ammo2right -> [2](0x203)
 *   ammo1up -> [3](0x204)   ammo1left -> [4](0x205)   ammo1right -> [5](0x206)
 */
// #define AMMO2UP_RPM           5138.9f   /* ammo2up    [0] 0x201 基准转速 */
// #define AMMO2LEFT_RPM         4984.8f   /* ammo2left  [1] 0x202 基准转速 */
// #define AMMO2RIGHT_RPM        4984.8f   /* ammo2right [2] 0x203 基准转速 */
// #define AMMO1UP_RPM           4984.8f   /* ammo1up    [3] 0x204 基准转速（发弹检测看这只轮子） */
// #define AMMO1LEFT_RPM         4830.6f   /* ammo1left  [4] 0x205 基准转速 */
// #define AMMO1RIGHT_RPM        4830.6f   /* ammo1right [5] 0x206 基准转速 */
#define AMMO2UP_RPM           4400.0f   /* ammo2up    [0] 0x201 基准转速 */
#define AMMO2LEFT_RPM         4200.0f   /* ammo2left  [1] 0x202 基准转速 */
#define AMMO2RIGHT_RPM        4200.0f   /* ammo2right [2] 0x203 基准转速 */
#define AMMO1UP_RPM           4200.0f   /* ammo1up    [3] 0x204 基准转速（发弹检测看这只轮子） */
#define AMMO1LEFT_RPM         4100.0f   /* ammo1left  [4] 0x205 基准转速 */
#define AMMO1RIGHT_RPM        4100.0f   /* ammo1right [5] 0x206 基准转速 */
/* 摩擦轮安装方向：+1.0f 与电机正方向一致，-1.0f 取反（对射的左右轮转向相反就靠这里调）。
 * 最终下发给速度环的目标转速 = 安装方向_SIGN * (基准转速_RPM + 发数补偿量) */
#define AMMO2UP_SIGN          1.0f
#define AMMO2LEFT_SIGN       (-1.0f)
#define AMMO2RIGHT_SIGN       1.0f
#define AMMO1UP_SIGN          1.0f
#define AMMO1LEFT_SIGN       (-1.0f)
#define AMMO1RIGHT_SIGN       1.0f

/* ==========================================================================
 * 其余可调参数（时间、PID/ADRC、补偿、滤波门限）
 * ========================================================================== */
#define AMMO_PERIOD_MS        2          /* 本任务控制周期（ms），即 500Hz（分频后每拍 2ms） */
#define AMMO_TICK_DIV         2          /* 1ms 基准分频：每 2 拍执行一次 */
#define SHOOT_FLAG_HOLD_MS    4500       /* 打出一发后 shoot_flag 保持 0 的时间（ms） */
#define MOTOR_FLT_FS_HZ       1000.0f    /* 转速滤波采样率（Hz），与 CAN 反馈频率 1kHz 一致 */
#define AMMO_ARM_BLANK_MS     6000       /* 刚进入发射状态后的空转屏蔽时间（ms），期间不算发弹 */
#define AMMO_DETECT_MOTOR     3          /* 发弹检测用哪一路下标：3 = ammo1up(0x204) 一级上轮 */
#define AMMO_MOTOR_NUM        6          /* 摩擦轮总数量 */

#define USE_PID               1          /* 摩擦轮速度环算法：1 = 用 PID（当前生效） */
#define USE_ADRC              0          /* 摩擦轮速度环算法：1 = 用 ADRC（改这里需把上面 USE_PID 设 0） */

/* ---- 拨盘速度环 PID 与卡弹判定参数 ---- */
#define TRIGGER_PID_KP        10.0f      /* 拨盘速度环 Kp */
#define TRIGGER_PID_KI        1.5f       /* 拨盘速度环 Ki */
#define TRIGGER_PID_KD        2.5f       /* 拨盘速度环 Kd */
#define TRIGGER_PID_MAX_OUT   15000.0f   /* 拨盘输出电流限幅 */
#define TRIGGER_PID_MAX_IOUT  12000.0f   /* 拨盘积分限幅（0 = 不限幅） */

/* 卡弹判断：起转后先等 TRIGGER_WAIT_TICKS 拍不判卡弹；之后若转速高于 STALL_RPM
 * （拨弹方向为负转速，接近 0 说明没转起来），连续 STALL_TICKS 拍即判卡弹并退弹。
 * 所有 XXX_TICKS 单位为拍（1 拍 = AMMO_PERIOD_MS = 2ms）。 */
#define TRIGGER_WAIT_TICKS    (500 / AMMO_PERIOD_MS)  /* 起转 500ms 后再判卡弹 */
#define TRIGGER_BACK_TICKS    (500 / AMMO_PERIOD_MS)  /* 每次退弹持续 500ms */
#define TRIGGER_STALL_RPM     (-30)                   /* 转速高于 -30 rpm 视为转不动 */
#define TRIGGER_STALL_TICKS   (100 / AMMO_PERIOD_MS)  /* 连续 100ms 满足才确认卡弹 */
#define TRIGGER_STALL_MAX     3                       /* 连续卡弹退弹 3 次后停车保护 */
#define TRIGGER_SHOT_HOLD_MS  1000                    /* 每打出一发（掉速检测计数+1）后拨盘停转的间隔(ms)，0=不暂停 */

/* 摩擦轮数组：由顶部速度/方向宏填进来，顺序严格对应下标 [0]~[5]（不要调换顺序） */
static const float ammo_set_base[AMMO_MOTOR_NUM] = {
    AMMO2UP_RPM,   AMMO2LEFT_RPM,   AMMO2RIGHT_RPM,
    AMMO1UP_RPM,   AMMO1LEFT_RPM,   AMMO1RIGHT_RPM
};
static const float ammo_set_sign[AMMO_MOTOR_NUM] = {
    AMMO2UP_SIGN,  AMMO2LEFT_SIGN,  AMMO2RIGHT_SIGN,
    AMMO1UP_SIGN,  AMMO1LEFT_SIGN,  AMMO1RIGHT_SIGN
};

/* ---- 弹速补偿：每检测到一发，设定值累加一次 step；超过窗口时间没发弹则清零 ----
 * 这些是 volatile 全局变量，可以直接用调试器 / EmberProbe 在线改数值调参。 */
volatile uint8_t  ammo_comp_en        = 1;                                           /* 1=开启逐发补偿，0=关闭 */
volatile float    ammo_comp_step[AMMO_MOTOR_NUM] = {-2.0f, -2.0f, -2.0f, -2.0f, -2.0f, -2.0f}; /* 每发增量(rpm) */
volatile float    ammo_comp_max[AMMO_MOTOR_NUM]  = {500.0f, 500.0f, 500.0f, 500.0f, 500.0f, 500.0f}; /* 补偿限幅 */
volatile uint16_t ammo_comp_window_ms = 2000;                                        /* 无发弹复位窗口(ms) */
volatile float    ammo_comp[AMMO_MOTOR_NUM]      = {0};                              /* 当前已累积的补偿量(rpm) */
static   TickType_t ammo_comp_last_tick = 0;                                         /* 上一次累加补偿的时刻 */

/* ---- 掉速检测门限（也可在线改） ---- */
volatile float    ammo_dip_trig_rpm    = 50.0f;  /* 掉幅大于此值(rpm) 判为打出一发 */
volatile float    ammo_dip_rearm_rpm   = 20.0f;  /* 掉幅回落到此值(rpm) 以下开始计时，准备下一发 */
volatile uint16_t ammo_rearm_quiet_ms  = 50;     /* 掉幅持续低于回落门限这么久(ms)后重新允许计数 */
volatile uint16_t ammo_min_interval_ms = 0;      /* 相邻两发最小间隔(ms)（0 = 不限制） */

/* ---- 调试观察量 ---- */
volatile float      ammo_dbg_dip  = 0.0f;    /* 最近一次触发时的掉幅(rpm) */
volatile TickType_t ammo_dbg_tick = 0;       /* 最近一次触发时刻(ms) */

/* ---- 转速滤波开关与参数（CAN 中断 1kHz 里使用） ---- */
volatile uint8_t motor_flt_ma_en    = 1;     /* 滑动平均滤波开关 */
volatile uint8_t motor_flt_ma_win   = 10;    /* 滑动平均窗口长度（代码内上限截到 6，见 motor.c） */
volatile uint8_t motor_flt_lp_en    = 1;     /* 一阶低通滤波开关 */
volatile float   motor_flt_lp_fc    = 10.0f; /* 低通截止频率(Hz) */
volatile float   motor_flt_lp_alpha = 0.0f;  /* 低通系数 alpha（按上面 fc 自动算出） */

/* ---- 速度环控制器对象 ---- */
pid_type_def  ammo_vel_pid[AMMO_MOTOR_NUM];   /* 6 路摩擦轮 PID 控制器实例 */
ADRC_type_def ammo_vel_adrc[AMMO_MOTOR_NUM];  /* 6 路摩擦轮 ADRC 控制器实例（USE_PID=1 时未使用） */

/* 摩擦轮 PID 参数 {Kp, Ki, Kd}：命名与上面转速宏对应；顺序见 PID_init 调用处 */
fp32 ammo2up_PID[3]    = {1.8f, 0.009f, 0.2f};
fp32 ammo2left_PID[3]  = {1.8f, 0.009f, 0.2f};
fp32 ammo2right_PID[3] = {1.8f, 0.009f, 0.2f};
fp32 ammo1up_PID[3]    = {1.8f, 0.009f, 0.2f};
fp32 ammo1left_PID[3]  = {1.8f, 0.009f, 0.2f};
fp32 ammo1right_PID[3] = {1.8f, 0.009f, 0.2f};

#define AMMO_PID_MAX_OUT    5000.0f   /* 摩擦轮 PID 输出电流限幅 */
#define AMMO_PID_MAX_IOUT   450.0f    /* 摩擦轮 PID 积分限幅 */

float   ammo_speed_lpf[AMMO_MOTOR_NUM] = {0};   /* 控制实际使用的滤波后转速(rpm) */
int16_t ammo_out[AMMO_MOTOR_NUM]       = {0};   /* 速度环输出的电流指令 */
float   ammo_dip_peak[AMMO_MOTOR_NUM]  = {0};   /* 触发那一拍记录的 6 路掉幅快照(rpm) */
float   ammo_dip_max[AMMO_MOTOR_NUM]   = {0};   /* 本次发射使能以来的最大掉幅记录(rpm) */
uint16_t ammo_drop_count = 0;                   /* 累计发弹计数（停机复位时清零） */

/* ---- 内部跨拍状态（只在各功能函数内部维护，外部不用关心） ---- */
static uint16_t   shoot_flag_last_count = 0;   /* shoot_flag 上次看到的发弹计数 */
static TickType_t shoot_flag_until      = 0;    /* shoot_flag 保持为 0 的截止时刻 */
static TickType_t detect_blank_until    = 0;    /* 空转屏蔽期截止时刻（只控制发弹计数，不控制拨盘） */
static TickType_t trigger_delay_until   = 0;    /* 拨盘延迟启动的截止时刻（在这之前拨盘不转） */
static TickType_t last_shot_tick        = 0;    /* 上一发打出的时刻 */
static TickType_t rearm_quiet_since     = 0;    /* 开始"掉幅已回落"计时的时刻 */
static uint8_t    shot_armed            = 1;    /* 1=当前允许计数下一发，0=等待回落恢复中 */
static uint16_t   comp_shot_seen        = 0;    /* 补偿逻辑上次看到的发弹计数 */

/* ==========================================================================
 * 外部变量
 * ========================================================================== */
extern data_g2c_gimbal_t  data_g2c_gimbal;     /* 遗留板间结构体：shoot_flag 写在这里（见 Ammo_ShootFlag 注释） */
extern data_motor_t       data_motor;          /* 电机反馈（CAN_receive.c 中断里更新） */
extern data_rc_t          data_rc;             /* DT7 遥控器数据（GIMBAL_RC_SOURCE==1 时 GIMBAL_RC 展开为它） */
extern VT13_data_rc_t     VT13_data_rc;        /* VT13 图传遥控数据（GIMBAL_RC_SOURCE==0 时 GIMBAL_RC 展开为它） */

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

/* 拨盘内部状态机：IDLE(准备) -> SHOOT(正转拨弹) <-> BACK(卡弹退弹)；卡弹超限回 IDLE */
typedef enum
{
    TRIGGER_IDLE = 0,   /* 停转 / 复位态 */
    TRIGGER_SHOOT,      /* 正常拨弹 */
    TRIGGER_BACK,       /* 退弹倒转 */
} trigger_state_e;

static pid_type_def    trigger_pid;                                            /* 拨盘速度环 PID */
static const fp32      trigger_pid_param[3] = {TRIGGER_PID_KP, TRIGGER_PID_KI, TRIGGER_PID_KD};
static trigger_state_e trigger_state     = TRIGGER_IDLE;
static uint16_t        trigger_ticks     = 0;     /* 当前状态已运行拍数 */
static uint16_t        trigger_stall_n   = 0;     /* 连续满足"转不动"的拍数 */
static uint16_t        trigger_stall_cnt = 0;     /* 累计卡弹退弹次数 */
static uint16_t        trigger_shot_seen = 0;     /* 已响应的发弹计数（掉速检测 ammo_drop_count） */
static TickType_t      trigger_hold_until = 0;    /* 打出一发后的拨盘暂停截止时刻 */

/* ==========================================================================
 * 主任务（每 2ms 执行一次）
 * ========================================================================== */
void Ammo_Task(void const * argument)
{
    uint8_t tick_div = 0;

    Ammo_FilterUpdateCoeff();

    /* ---- 6 个摩擦轮 PID 初始化：下标与 PID 参数名的对应关系以这里为准 ---- */
    PID_init(&ammo_vel_pid[0], PID_DELTA, ammo2up_PID,    AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT); /* [0] 0x201 */
    PID_init(&ammo_vel_pid[1], PID_DELTA, ammo2left_PID,  AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT); /* [1] 0x202 */
    PID_init(&ammo_vel_pid[2], PID_DELTA, ammo2right_PID, AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT); /* [2] 0x203 */
    PID_init(&ammo_vel_pid[3], PID_DELTA, ammo1up_PID,    AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT); /* [3] 0x204 */
    PID_init(&ammo_vel_pid[4], PID_DELTA, ammo1left_PID,  AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT); /* [4] 0x205 */
    PID_init(&ammo_vel_pid[5], PID_DELTA, ammo1right_PID, AMMO_PID_MAX_OUT, AMMO_PID_MAX_IOUT); /* [5] 0x206 */

    /* ADRC 参数：w0, wc, b0, r, h, out_max（USE_PID=1 时不参与控制） */
    ADRC_Init(&ammo_vel_adrc[0], ADRC_VEL, 12.0f, 3.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[1], ADRC_VEL, 12.0f, 3.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[2], ADRC_VEL, 12.0f, 3.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[3], ADRC_VEL, 15.0f, 3.0f, 4.5f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[4], ADRC_VEL, 15.0f, 4.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);
    ADRC_Init(&ammo_vel_adrc[5], ADRC_VEL, 15.0f, 4.0f, 5.0f, 4500.0f, 0.001f, 4000.0f);

    /* 拨盘速度环初始化 */
    PID_init(&trigger_pid, PID_DELTA, trigger_pid_param, TRIGGER_PID_MAX_OUT, TRIGGER_PID_MAX_IOUT);

    static uint8_t last_ammo_state = 0xFF;   /* 上一拍的发射状态（初始 0xFF 确保首拍触发一次状态变化处理） */
    static float   last_lp_fc      = -1.0f;  /* 上一拍的低通截止频率（检测在线改参用） */

    while (1)
    {
        /* 1ms 基准分频：未到 2ms 直接睡 1ms 跳过 */
        if (++tick_div < AMMO_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        /* ---- 1. 若低通截止频率被在线改动了，重算滤波系数 ---- */
        if (motor_flt_lp_fc != last_lp_fc)
        {
            last_lp_fc = motor_flt_lp_fc;
            Ammo_FilterUpdateCoeff();
        }

        /* ---- 2. 取出滤波后转速，并读走本拍的中断掉幅峰值（读后清零） ---- */
        for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
        {
            ammo_speed_lpf[i] = data_motor.Ammo_motor_measure[i].speed_lp;
        }

        float dip_peak[AMMO_MOTOR_NUM];
        Ammo_TakeDipPeak(dip_peak);

        /* ---- 3. 刚进入 status_ammo == 1 时：重置发弹记录、记拨盘延迟启动时刻 ---- */
        if (GIMBAL_RC.status_ammo != last_ammo_state)
        {
            last_ammo_state = GIMBAL_RC.status_ammo;
            if (last_ammo_state == 1)
            {
                Ammo_DropDetect_Arm();
                /* 摩擦轮先转 TRIGGER_DELAY_START_MS（默认 2 秒），到点后拨盘才启动 */
                trigger_delay_until = xTaskGetTickCount() + pdMS_TO_TICKS(TRIGGER_DELAY_START_MS);
            }
        }

        /* ---- 4. 过了空转屏蔽期且处于发射状态才检测发弹，否则撤销计数许可 ---- */
        if (GIMBAL_RC.status_ammo == 1 &&
            (int32_t)(xTaskGetTickCount() - detect_blank_until) >= 0)
        {
            Ammo_DropDetect(dip_peak);
        }
        else
        {
            shot_armed = 0;
        }

        Ammo_ShootFlag();

        /* ---- 5. 摩擦轮输出 ---- */
        switch (GIMBAL_RC.status_ammo)
        {
            case 0:   /* 停转 */
            case 2:   /* 目前与停转一样不转（预留挡位） */
                Ammo_ResetController();
                Ammo_SendZero();
                break;

            case 1:   /* 发射：摩擦轮速度闭环运行 */
            {
                float set_all[AMMO_MOTOR_NUM];

                /* 逐发转速补偿：每打一发把补偿量加一格，超时没打弹则归零重计 */
                if (ammo_comp_en)
                {
                    TickType_t now = xTaskGetTickCount();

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

                /* 最终目标转速 = 方向 * (顶部基准转速 + 逐发补偿量) */
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                {
                    set_all[i] = ammo_set_sign[i] * (ammo_set_base[i] + ammo_comp[i]);
                }

                /* 速度环计算输出电流 */
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                {
#if USE_PID
                    ammo_out[i] = PID_calc(&ammo_vel_pid[i], ammo_speed_lpf[i], set_all[i]);
#elif USE_ADRC
                    ammo_out[i] = ADRC_Calc(&ammo_vel_adrc[i], ammo_speed_lpf[i], set_all[i], 0);
#endif
                }

                /* 打包 CAN1 控制帧：0x200 发前 4 个轮，0x1FF 发后 2 个轮（后两槽补 0） */
                DJ_124_ctrl(&hcan1, 0x200, ammo_out[0], ammo_out[1], ammo_out[2], ammo_out[3]);
                DJ_124_ctrl(&hcan1, 0x1FF, ammo_out[4], ammo_out[5], 0, 0);
            }
            break;

            default:
                Ammo_ResetController();
                Ammo_SendZero();
                break;
        }

        /* ---- 6. 拨盘控制（只有 status_ammo == 1 才转） ---- */
        Ammo_TriggerUpdate(GIMBAL_RC.status_ammo);

        osDelay(1);   /* 配合上面的分频：实际控制周期为 2ms（500Hz） */
    }
}

/** @brief 拨盘停机复位并下发全零帧（reset_stall=1 时连卡弹计数一起清零） */
static void Ammo_TriggerStop(uint8_t reset_stall)
{
    PID_clear(&trigger_pid);
    trigger_state   = TRIGGER_IDLE;
    trigger_ticks   = 0;
    trigger_stall_n = 0;
    if (reset_stall) trigger_stall_cnt = 0;
    DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, 0, 0);
}

/* ==========================================================================
 * 拨盘状态机：IDLE -> SHOOT 正常拨弹；转不动判卡弹 -> BACK 退弹；
 * 退弹结束回 SHOOT，连续卡弹满 TRIGGER_STALL_MAX 次回 IDLE 保护
 * （ammo_status 仍为 1 时 IDLE 下一拍又会进 SHOOT，见 IDLE 分支）。
 * 掉速检测到发弹计数 +1 后，拨盘暂停 TRIGGER_SHOT_HOLD_MS 再继续。
 * 反馈用未滤波 speed_rpm，控制帧走 CAN2 0x1FF 第 3 槽。
 * ========================================================================== */
static void Ammo_TriggerUpdate(uint8_t ammo_status)
{
    int16_t    out = 0;
    TickType_t now = xTaskGetTickCount();

    /* 以下两种情况拨盘保持不转并复位：
     *   1) 非发射状态（ammo_status != 1）
     *   2) 摩擦轮起转后的 TRIGGER_DELAY_START_MS 延时内 */
    if (ammo_status != 1 || (int32_t)(now - trigger_delay_until) < 0)
    {
        Ammo_TriggerStop(1);
        trigger_shot_seen  = ammo_drop_count;
        trigger_hold_until = 0;
        return;
    }

    /* 掉速检测判定打出一发（ammo_drop_count +1）-> 暂停拨盘 TRIGGER_SHOT_HOLD_MS */
    if (ammo_drop_count != trigger_shot_seen)
    {
        trigger_shot_seen  = ammo_drop_count;
        trigger_hold_until = now + pdMS_TO_TICKS(TRIGGER_SHOT_HOLD_MS);
    }
    if ((int32_t)(now - trigger_hold_until) < 0)
    {
        Ammo_TriggerStop(1);
        return;
    }

    const float rpm = (float)data_motor.Trigger_motor_measure.speed_rpm;

    switch (trigger_state)
    {
        /* 停转态：只要处于发射状态，下一拍立即转入 SHOOT */
        case TRIGGER_IDLE:
            PID_clear(&trigger_pid);
            out = 0;
            trigger_ticks     = 0;
            trigger_stall_n   = 0;
            trigger_stall_cnt = 0;
            PID_clear(&trigger_pid);
            trigger_state = TRIGGER_SHOOT;
            break;

        /* 正常拨弹：目标转速取顶部宏 TRIGGER_SHOOT_RPM */
        case TRIGGER_SHOOT:
            out = (int16_t)PID_calc(&trigger_pid, rpm, (float)TRIGGER_SHOOT_RPM);
            trigger_ticks++;

            /* 刚起转 WAIT 时间内不判卡弹，避免启动加速段误判 */
            if (trigger_ticks > TRIGGER_WAIT_TICKS)
            {
                if (rpm > (float)TRIGGER_STALL_RPM)
                {
                    /* 目标 -1000 而实际高于 -40，说明没转起来，可能是卡弹 */
                    trigger_stall_n++;
                    if (trigger_stall_n >= TRIGGER_STALL_TICKS)
                    {
                        trigger_ticks   = 0;
                        trigger_stall_n = 0;
                        trigger_state   = TRIGGER_BACK;   /* 确认卡弹 -> 进退弹 */
                    }
                }
                else
                {
                    trigger_stall_n = 0;                  /* 转速拉起来了，重新计 */
                }
            }
            break;

        /* 退弹倒转：目标转速取顶部宏 TRIGGER_BACK_RPM，转够时间就回 SHOOT */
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
                    /* 连续卡弹次数达上限：回 IDLE 保护（避免一直顶弹） */
                    trigger_stall_cnt = 0;
                    trigger_state     = TRIGGER_IDLE;
                }
                else
                {
                    trigger_state = TRIGGER_SHOOT;
                }
            }
            break;

        default:
            trigger_state = TRIGGER_IDLE;
            out = 0;
            break;
    }

    /* 0x1FF 第 3 槽对应拨盘（反馈 0x207），其余槽填 0 */
    DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, (int16_t)out, 0);
}

/* ==========================================================================
 * 辅助：复位摩擦轮控制器 / 发全零电流帧
 * ========================================================================== */
static void Ammo_ResetController(void)
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        ADRC_Reset(&ammo_vel_adrc[i]);
        PID_clear(&ammo_vel_pid[i]);
        ammo_out[i] = 0;
    }
    Ammo_DropDetect_Reset();
}

static void Ammo_SendZero(void)
{
    DJ_124_ctrl(&hcan1, 0x200, 0, 0, 0, 0); /* [0..3] 电流给 0 */
    DJ_124_ctrl(&hcan1, 0x1FF, 0, 0, 0, 0); /* [4..5] 电流给 0 */
}

/* ==========================================================================
 * 低通滤波系数：alpha = 1 - e^(-2*pi*fc/fs)，截止频率非法时直通(alpha=1)
 * ========================================================================== */
static void Ammo_FilterUpdateCoeff(void)
{
    float fc = motor_flt_lp_fc;

    if (fc <= 0.0f || fc > MOTOR_FLT_FS_HZ * 0.5f)
    {
        motor_flt_lp_alpha = 1.0f;   /* 截止频率非法 -> 不滤波 */
    }
    else
    {
        motor_flt_lp_alpha = 1.0f - expf(-2.0f * 3.14159265f * fc / MOTOR_FLT_FS_HZ);
    }
}

/* ==========================================================================
 * 发射标志 shoot_flag（写入遗留结构体 data_g2c_gimbal.g2c_info_shoot_flag）
 *
 * 注意：当前 Link 板间协议(0x511)并未携带这个字段，且拨盘实际控制用的是
 * status_ammo 而非 shoot_flag——所以本函数目前只更新内部标志位，不影响拨盘启停。
 * 原设计意图：
 *   status_gimbal == 2(前向)：空转屏蔽期内为 0；每打一发后保持 4.5s 为 0，其余为 1
 *   status_gimbal == 1(后向)：恒为 1
 *   其它                    ：恒为 0
 * ========================================================================== */
static void Ammo_ShootFlag(void)
{
    if (GIMBAL_RC.status_gimbal == 2)
    {
        TickType_t now = xTaskGetTickCount();

        /* 起轮空转屏蔽期内不准打弹 */
        if (GIMBAL_RC.status_ammo == 1 && (int32_t)(now - detect_blank_until) < 0)
        {
            data_g2c_gimbal.g2c_info_shoot_flag = 0;
            return;
        }

        if (ammo_drop_count != shoot_flag_last_count)
        {
            shoot_flag_last_count = ammo_drop_count;
            shoot_flag_until      = now + pdMS_TO_TICKS(SHOOT_FLAG_HOLD_MS);
        }

        data_g2c_gimbal.g2c_info_shoot_flag =
            ((int32_t)(now - shoot_flag_until) < 0) ? 0 : 1;
    }
    else if (GIMBAL_RC.status_gimbal == 1)
    {
        shoot_flag_until = 0;
        data_g2c_gimbal.g2c_info_shoot_flag = 1;
    }
    else
    {
        shoot_flag_until = 0;
        data_g2c_gimbal.g2c_info_shoot_flag = 0;
    }
}

/* ==========================================================================
 * 读走中断里统计的"滤波转速 - 原始转速"差值峰值并清零（供下一拍重新统计）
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
 * 发弹计数（带滞回防抖，只看 AMMO_DETECT_MOTOR 指定的下标 3 号轮）
 *   shot_armed == 1：掉幅 > trig 记一发，随后立刻解除武装(shot_armed=0)
 *   shot_armed == 0：等掉幅回落到 rearm 以下并持续 quiet_ms，才重新武装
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
            uint8_t allow = 1;
            if (ammo_min_interval_ms > 0 &&
                (int32_t)(now - last_shot_tick) < (int32_t)pdMS_TO_TICKS(ammo_min_interval_ms))
            {
                allow = 0;   /* 距上一发太近，不满足最小间隔则不记账 */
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

            /* 不管这发是否记账，都先进入"等回落"状态 */
            shot_armed        = 0;
            rearm_quiet_since = 0;
        }
    }
    else
    {
        /* 等待回落期间持续更新最大峰值观察量 */
        if (d > ammo_dip_max[AMMO_DETECT_MOTOR] && d > ammo_dbg_dip)
        {
            ammo_dbg_dip = d;
        }

        if (d > ammo_dip_rearm_rpm)
        {
            rearm_quiet_since = 0;            /* 还没回落，重新等 */
        }
        else if (rearm_quiet_since == 0)
        {
            rearm_quiet_since = now;          /* 开始记录"安静"起点 */
        }
        else if ((int32_t)(now - rearm_quiet_since) >= (int32_t)pdMS_TO_TICKS(ammo_rearm_quiet_ms))
        {
            shot_armed = 1;                   /* 安静够久了，允许数下一发 */
        }
    }
}

/* ==========================================================================
 * 刚切入发射状态(status_ammo 变 1)：清空上次计数记录 + 开启 6s 空转屏蔽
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
 * 退出发射状态（停机）：把发弹计数、掉幅记录、shoot_flag 全部清零复位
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
