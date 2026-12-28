/**
  * @file    Ammo.c
  * @brief   发射任务：6 路摩擦轮速度闭环 + 拨盘单发控制 + 掉速发弹检测 + 逐发转速补偿
  *
  * 一、电机接线（反馈 ID / 控制槽）
  *   摩擦轮 6 个（CAN1）：[0]ammo2up 0x201  [1]ammo2left 0x202  [2]ammo2right 0x203
  *                       [3]ammo1up 0x204  [4]ammo1left 0x205  [5]ammo1right 0x206
  *     [0..3] 走控制帧 0x200 的 4 个槽，[4..5] 走控制帧 0x1FF 前 2 槽。
  *   拨盘 1 个（CAN2）：反馈 0x207，控制走 0x1FF 第 3 槽。
  *   发弹检测只看 [3] ammo1up（一级上轮）。
  *
  * 二、发射档位（遥控器 GIMBAL_RC.status_ammo）
  *   0 = 停转；2 = 同 0（预留）；1 = 发射：
  *     · 摩擦轮先空转 WHEEL_SPINUP_MS(4000ms)，这段时间拨盘不动；
  *     · 之后进入视觉 fire 单发门控：fire 从 0 变 1（一次 fire）且距上一发收尾满 SHOT_INTERVAL_MS(1500ms) 才推一发，
 *       一次 fire 只打一发（fire 保持高电平不会连发）；
  *     · 推弹中锁存，直到「拨盘走满一齿 且 3 号轮掉速确认弹已打出」才收尾；
  *       走满一齿但没看到掉速就继续顶，最多多顶 1/4 齿兜底；另有 PUSH_MAX_MS(1200ms) 超时兜底；
  *     · 收尾后先主动刹车（按转速反向给电流）把惯性刹停，再全零停机，停满冷却时间；
  *     · 重复直到 fire 变 0。
  *   推弹期间把 trigger_firing_fb 置 1，供视觉状态位 bit1(FIRING) 使用。
  *
  * 三、发弹计数（掉速检测）
  *   CAN 中断里算「滤波转速 - 原始转速」的掉幅峰值；本任务每拍读走清零。
  *   掉幅 > ammo_dip_trig_rpm 记一发；之后要等掉幅落回 ammo_dip_rearm_rpm 以下并安静
  *   ammo_rearm_quiet_ms，才允许数下一发；两发间隔小于 ammo_min_interval_ms 不重复计数。
  *   刚进发射档的前 SHOT_BLANK_MS(3900ms) 不计数（空转屏蔽，避免起转误触发）。
  *
  * 四、逐发补偿
  *   每计一发，6 轮目标转速各加 ammo_comp_step；超过 ammo_comp_window_ms 没再发弹就清零。
  *
  * 五、拨盘位置控制
  *   用转速积分出多圈位置（圈），参考位置按目标转速推进，位置误差做 P+I，
  *   再加 Kd × 速度误差做阻尼；电流限幅 trig_out_lo / trig_out_hi。
  *   一齿 = 减速比 / 齿数 = (3591/187)/6 ≈ 3.2005 电机圈。
  */
#include "Ammo.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "Gimbal.h"      /* GIMBAL_RC（status_ammo / status_gimbal） */
#include "math.h"
#include "UART_miniPC.h"   /* data_miniPC_aim.fire / miniPC_target_online */
#include "can.h"

/* ==========================================================================
 * 一、机械参数（一般不改）
 * ========================================================================== */
#define AMMO_MOTOR_NUM         6        /* 摩擦轮数量 */
#define DIAL_TEETH            6        /* 拨盘齿数 */
#define GEARBOX_MOTOR_TEETH   187      /* 减速箱：电机侧齿数 */
#define GEARBOX_DIAL_TEETH    3591     /* 减速箱：拨盘侧齿数 */
#define GEARBOX_RATIO         ((float)GEARBOX_DIAL_TEETH / (float)GEARBOX_MOTOR_TEETH) /* ≈19.2032 */
#define ONE_TOOTH_MOTOR_REV   (GEARBOX_RATIO / (float)DIAL_TEETH) /* 一齿 = 电机转 3.2005 圈 */

/* ==========================================================================
 * 二、日常常改参数：摩擦轮目标转速与转向
 *   目标转速填正数，实际转向由 SIGN 决定（+1 同电机正向，-1 反向）。
 *   下标：[0]ammo2up [1]ammo2left [2]ammo2right [3]ammo1up(检测用) [4]ammo1left [5]ammo1right
 *   60mm 轮、弹速 15m/s 时基准约 4774rpm；一级(ammo1)比二级(ammo2)慢 500，每级 up 比左右快 200。
 * ========================================================================== */
#define AMMO2UP_RPM           4474.6f   /* [0] 二级上轮目标转速 */
#define AMMO2LEFT_RPM         4274.6f   /* [1] 二级左轮 */
#define AMMO2RIGHT_RPM        4274.6f   /* [2] 二级右轮 */
#define AMMO1UP_RPM           4074.6f   /* [3] 一级上轮（发弹检测看这只） */
#define AMMO1LEFT_RPM         3874.6f   /* [4] 一级左轮 */
#define AMMO1RIGHT_RPM        3874.6f   /* [5] 一级右轮 */

#define AMMO2UP_SIGN          1.0f      /* [0] 转向 */
#define AMMO2LEFT_SIGN       (-1.0f)    /* [1] 转向 */
#define AMMO2RIGHT_SIGN       1.0f      /* [2] 转向 */
#define AMMO1UP_SIGN          1.0f      /* [3] 转向 */
#define AMMO1LEFT_SIGN       (-1.0f)    /* [4] 转向 */
#define AMMO1RIGHT_SIGN       1.0f      /* [5] 转向 */

static const float ammo_set_base[AMMO_MOTOR_NUM] = {
    AMMO2UP_RPM, AMMO2LEFT_RPM, AMMO2RIGHT_RPM,
    AMMO1UP_RPM, AMMO1LEFT_RPM, AMMO1RIGHT_RPM
};
static const float ammo_set_sign[AMMO_MOTOR_NUM] = {
    AMMO2UP_SIGN, AMMO2LEFT_SIGN, AMMO2RIGHT_SIGN,
    AMMO1UP_SIGN, AMMO1LEFT_SIGN, AMMO1RIGHT_SIGN
};

/* ==========================================================================
 * 三、拨盘单发参数
 * ========================================================================== */
#define AMMO_PERIOD_MS         2        /* 本任务控制周期(ms) */
#define AMMO_TICK_DIV          2        /* 1ms 基准分频：每 2 拍跑一次 */
#define WHEEL_SPINUP_MS        4000     /* 进发射档后摩擦轮先空转多久(ms)，之后拨盘才允许转 */
#define SHOT_INTERVAL_MS       1500     /* 两发最小间隔(ms)：收尾后要停这么久才允许下一发 */
#define PUSH_MAX_MS            1200     /* 单发最长推进时间(ms)，超时强制收尾 */
#define PUSH_RPM               (-1500.0f) /* 推弹目标转速(电机 rpm，负=拨弹方向)：一齿约 128ms，落在视觉 fire 脉冲内 */
#define SHOT_BLANK_MS          3900     /* 进发射档后多久内不数发弹(ms)：须早于 WHEEL_SPINUP_MS，否则第一发掉速被挡掉会多顶 */
#define SHOT_DETECT_INDEX      3        /* 用哪一路摩擦轮做发弹检测：3 = 一级上轮 */
#define MOTOR_FLT_FS_HZ        1000.0f  /* 转速滤波采样率(Hz)，与 CAN 反馈 1kHz 一致 */

/* ==========================================================================
 * 四、摩擦轮速度环 PID
 * ========================================================================== */
#define WHEEL_PID_MAX_OUT      5000.0f  /* 摩擦轮电流限幅 */
#define WHEEL_PID_MAX_IOUT     450.0f   /* 摩擦轮积分限幅 */

/* ==========================================================================
 * 五、运行中可在线改的参数（都是 volatile，调试器直接改 RAM 即生效）
 * ========================================================================== */

/* ---- 逐发补偿 ---- */
volatile uint8_t  ammo_comp_en        = 0;      /* 1=开启逐发补偿，0=关闭 */
volatile float    ammo_comp_step[AMMO_MOTOR_NUM] = {-2.0f, -2.0f, -2.0f, -2.0f, -2.0f, -2.0f}; /* 每发增量(rpm) */
volatile float    ammo_comp_max[AMMO_MOTOR_NUM]  = {500.0f, 500.0f, 500.0f, 500.0f, 500.0f, 500.0f}; /* 补偿限幅(rpm) */
volatile uint16_t ammo_comp_window_ms = 6000;   /* 多久没发弹就把补偿清零(ms) */
volatile float    ammo_comp[AMMO_MOTOR_NUM]      = {0}; /* 当前累计补偿量(rpm) */
static   TickType_t ammo_comp_last_tick = 0;   /* 上次加补偿的时刻 */
static   uint16_t   comp_shot_seen = 0;         /* 补偿逻辑上次看到的发弹计数 */

/* ---- 掉速发弹检测门限 ---- */
volatile float    ammo_dip_trig_rpm    = 60.0f; /* 掉幅超过多少判为一发(rpm)；实测单发 100~250，噪声约 40 */
volatile float    ammo_dip_rearm_rpm   = 25.0f; /* 掉幅回落到多少以下才准备数下一发(rpm) */
volatile uint16_t ammo_rearm_quiet_ms  = 30;    /* 回落后要安静多久(ms)才重新允许计数 */
volatile uint16_t ammo_min_interval_ms = 650;   /* 两发最小间隔(ms)，防一发两段掉速被记成两发 */
volatile uint16_t ammo_arm_blank_ms    = SHOT_BLANK_MS; /* 进发射档后的空转屏蔽时间(ms)，在线可调 */

/* ---- 发弹记录（停机不清零，供事后核对） ---- */
volatile uint32_t ammo_shot_total   = 0;        /* 累计发弹数（只增，可写 0 清零） */
volatile uint32_t ammo_shot_tick_log[32];       /* 最近 32 发的时间戳(ms) 环形日志 */
volatile float    ammo_shot_dip_log[32];        /* 最近 32 发的掉幅(rpm) */
volatile uint16_t ammo_shot_log_idx = 0;        /* 日志写入位置 */
volatile float    ammo_dbg_dip      = 0.0f;     /* 最近一次的掉幅(rpm) */
volatile TickType_t ammo_dbg_tick   = 0;        /* 最近一次计数时刻(ms) */

/* ---- 最近一拍的 6 路掉幅快照（门控用原始掉速判弹是否进轮） ---- */
static float ammo_dip_now[AMMO_MOTOR_NUM] = {0};

/* ---- 转速滤波参数（CAN 中断 1kHz 里用，定义在此供 motor.c 引用） ---- */
volatile uint8_t motor_flt_ma_en    = 1;        /* 滑动平均开关 */
volatile uint8_t motor_flt_ma_win   = 10;       /* 滑动平均窗口（motor.c 内上限 6） */
volatile uint8_t motor_flt_lp_en    = 1;        /* 低通开关 */
volatile float   motor_flt_lp_fc    = 10.0f;    /* 低通截止频率(Hz) */
volatile float   motor_flt_lp_alpha = 0.0f;     /* 低通系数（由截止频率算出） */

/* ---- 摩擦轮速度环数据 ---- */
pid_type_def ammo_vel_pid[AMMO_MOTOR_NUM];
fp32 ammo2up_PID[3]    = {1.8f, 0.009f, 0.2f};
fp32 ammo2left_PID[3]  = {1.8f, 0.009f, 0.2f};
fp32 ammo2right_PID[3] = {1.8f, 0.009f, 0.2f};
fp32 ammo1up_PID[3]    = {1.8f, 0.009f, 0.2f};
fp32 ammo1left_PID[3]  = {1.8f, 0.009f, 0.2f};
fp32 ammo1right_PID[3] = {1.8f, 0.009f, 0.2f};

float    ammo_speed_lpf[AMMO_MOTOR_NUM] = {0};  /* 滤波后转速(rpm) */
int16_t  ammo_out[AMMO_MOTOR_NUM]       = {0};  /* 速度环输出电流 */
float    ammo_dip_peak[AMMO_MOTOR_NUM]  = {0};  /* 计数那一拍的 6 路掉幅 */
float    ammo_dip_max[AMMO_MOTOR_NUM]   = {0};  /* 本次发射以来的最大掉幅 */
uint16_t ammo_drop_count                = 0;    /* 本次发射发弹计数（停机清零） */

/* ---- 内部状态 ---- */
static TickType_t detect_blank_until  = 0;      /* 发弹检测屏蔽截止时刻 */
static TickType_t trigger_delay_until = 0;      /* 拨盘允许启动时刻（摩擦轮空转完） */
static TickType_t last_shot_tick      = 0;      /* 上一发计数时刻 */
static TickType_t rearm_quiet_since   = 0;      /* 掉幅开始回落的时刻 */
static uint8_t    shot_armed          = 1;      /* 1=可以数下一发，0=等回落后再武装 */

/* ---- 拨盘位置环参数 ---- */
volatile float    trig_pos_kp       = 3600.0f;  /* 位置比例增益（电流/圈误差） */
volatile float    trig_pos_ki       = 9000.0f;  /* 位置积分增益（电流/(圈·秒)） */
volatile float    trig_pos_kd       = 45.0f;    /* 速度阻尼（电流/rpm） */
volatile float    trig_pos_imax     = 15000.0f; /* 积分项电流上限 */
volatile float    trig_pos_err_rev  = 0.0f;     /* 观察量：位置误差(圈) */
volatile float    trig_pos_rev_now  = 0.0f;     /* 观察量：累计位置(圈)，由转速积分得到 */
volatile float    trig_out_lo       = -16000.0f;/* 电流下限（负=拨弹方向最大推力） */
volatile float    trig_out_hi       = 3000.0f;  /* 电流上限（正=反向刹车） */

static   double   trig_pos_ref_rev  = 0.0;      /* 位置参考(圈) */
static   double   trig_pos_rev_d    = 0.0;      /* 累计实际位置(圈)，转速积分 */
static   uint8_t  trig_pos_ref_valid = 0;       /* 0=下次进位置环把参考对齐当前位置 */
static   float    trig_pos_iout     = 0.0f;     /* 位置积分项电流 */

/* ---- 单发门控/收尾状态 ---- */
volatile uint16_t trig_shot_hold_ms = SHOT_INTERVAL_MS;     /* 两发间隔(ms)，在线可调 */
volatile uint16_t trig_shot_max_push_ms = PUSH_MAX_MS;      /* 单发最长推进(ms) */
volatile float    trig_fire_push_rpm = PUSH_RPM;            /* 推弹目标转速(rpm) */
volatile uint8_t  trigger_firing_fb = 0;                    /* 1=正在推弹（上报视觉 status bit1） */
static TickType_t trigger_hold_until = 0;       /* 冷却截止时刻，到点前不许再推 */
static uint16_t   trigger_shot_seen  = 0;       /* 已处理过的发弹计数 */
static uint8_t    fire_prev          = 0;       /* 上一拍 fire 电平，用于取上升沿（一次 fire 只打一发） */

/* ---- 收尾主动刹车：收尾先按转速反向给电流把惯性刹停，再全零停，防止滑行过冲把下一发预推出去 ---- */
volatile uint8_t  trig_brake_en   = 1;    /* 1=启用主动刹车，0=收尾直接全零停 */
volatile float    trig_brake_kd   = 4.0f; /* 刹车电流 = -kd × 当前转速(rpm) */
volatile uint16_t trig_brake_ms   = 150;  /* 最长刹车时间(ms) */
volatile uint16_t trig_brake_rpm  = 80;   /* 转速低于多少 rpm 算已停 */
static   uint8_t     trig_braking     = 0;/* 1=正在刹车 */
static   TickType_t  trig_brake_t0_ms = 0;/* 刹车开始时刻 */

/* ==========================================================================
 * 六、外部变量与内部函数声明
 * ========================================================================== */
extern data_motor_t data_motor;
extern data_rc_t    data_rc;      /* GIMBAL_RC 数据源（GIMBAL_RC_SOURCE==1） */

static void Ammo_FilterUpdateCoeff(void);
static void Ammo_TakeDipPeak(float dip[AMMO_MOTOR_NUM]);
static void Ammo_DropDetect(const float dip[AMMO_MOTOR_NUM]);
static void Ammo_DropDetect_Arm(void);
static void Ammo_DropDetect_Reset(void);
static void Ammo_ResetController(void);
static void Ammo_SendZero(void);
static void Ammo_TriggerUpdate(uint8_t ammo_status);

/* ==========================================================================
 * 七、主任务：每 2ms 执行一次
 * ========================================================================== */
void Ammo_Task(void const * argument)
{
    uint8_t tick_div = 0;

    Ammo_FilterUpdateCoeff();

    /* 6 个摩擦轮速度环 PID 初始化，下标与上面的转速/转向宏一一对应 */
    PID_init(&ammo_vel_pid[0], PID_DELTA, ammo2up_PID,    WHEEL_PID_MAX_OUT, WHEEL_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[1], PID_DELTA, ammo2left_PID,  WHEEL_PID_MAX_OUT, WHEEL_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[2], PID_DELTA, ammo2right_PID, WHEEL_PID_MAX_OUT, WHEEL_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[3], PID_DELTA, ammo1up_PID,    WHEEL_PID_MAX_OUT, WHEEL_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[4], PID_DELTA, ammo1left_PID,  WHEEL_PID_MAX_OUT, WHEEL_PID_MAX_IOUT);
    PID_init(&ammo_vel_pid[5], PID_DELTA, ammo1right_PID, WHEEL_PID_MAX_OUT, WHEEL_PID_MAX_IOUT);

    static uint8_t last_ammo_state = 0xFF;   /* 上一拍的发射档位（0xFF 保证首拍先走一次变化处理） */
    static float   last_lp_fc      = -1.0f;  /* 上一拍的低通截止频率，用来发现被在线改过 */

    while (1)
    {
        if (++tick_div < AMMO_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        /* 低通截止频率被在线改了，重算系数 */
        if (motor_flt_lp_fc != last_lp_fc)
        {
            last_lp_fc = motor_flt_lp_fc;
            Ammo_FilterUpdateCoeff();
        }

        /* 取本拍滤波转速，并读走中断里统计的掉幅峰值 */
        for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
        {
            ammo_speed_lpf[i] = data_motor.Ammo_motor_measure[i].speed_lp;
        }
        float dip_peak[AMMO_MOTOR_NUM];
        Ammo_TakeDipPeak(dip_peak);

        /* 刚切到发射档：清发弹记录，记下拨盘要等多久才能启动 */
        if (GIMBAL_RC.status_ammo != last_ammo_state)
        {
            last_ammo_state = GIMBAL_RC.status_ammo;
            if (last_ammo_state == 1)
            {
                Ammo_DropDetect_Arm();
                trigger_delay_until = xTaskGetTickCount() + pdMS_TO_TICKS(WHEEL_SPINUP_MS);
            }
        }

        /* 过了空转屏蔽期且处于发射档才数发弹 */
        if (GIMBAL_RC.status_ammo == 1 &&
            (int32_t)(xTaskGetTickCount() - detect_blank_until) >= 0)
        {
            Ammo_DropDetect(dip_peak);
        }

        /* 摩擦轮输出 */
        switch (GIMBAL_RC.status_ammo)
        {
            case 1:   /* 发射：摩擦轮速度闭环 */
            {
                float set_all[AMMO_MOTOR_NUM];

                /* 逐发补偿：每发加一格，超时没发弹清零 */
                if (ammo_comp_en)
                {
                    TickType_t now = xTaskGetTickCount();
                    if (ammo_comp_window_ms > 0 && ammo_comp_last_tick != 0 &&
                        (int32_t)(now - ammo_comp_last_tick) >
                        (int32_t)pdMS_TO_TICKS(ammo_comp_window_ms))
                    {
                        for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++) ammo_comp[i] = 0.0f;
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

                /* 目标转速 = 转向 × (基准 + 补偿)，再算速度环输出 */
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
                {
                    set_all[i] = ammo_set_sign[i] * (ammo_set_base[i] + ammo_comp[i]);
                    ammo_out[i] = PID_calc(&ammo_vel_pid[i], ammo_speed_lpf[i], set_all[i]);
                }

                /* 前 4 个轮发 0x200，后 2 个轮发 0x1FF */
                DJ_124_ctrl(&hcan1, 0x200, ammo_out[0], ammo_out[1], ammo_out[2], ammo_out[3]);
                DJ_124_ctrl(&hcan1, 0x1FF, ammo_out[4], ammo_out[5], 0, 0);
            }
            break;

            case 0:   /* 停转 */
            case 2:   /* 预留，同停转 */
            default:
                Ammo_ResetController();
                Ammo_SendZero();
                break;
        }

        /* 拨盘控制（只有发射档会转） */
        Ammo_TriggerUpdate(GIMBAL_RC.status_ammo);

        osDelay(1);   /* 与上面的分频配合，实际周期 2ms */
    }
}

/* ==========================================================================
 * 八、拨盘控制
 * ========================================================================== */

/** @brief 取电流上下限（允许把下限写大于上限，这里自动交换） */
static void Ammo_TriggerBounds(float *lo, float *hi)
{
    float l = trig_out_lo, h = trig_out_hi;
    if (h < l) { float t = l; l = h; h = t; }
    *lo = l;
    *hi = h;
}

/** @brief 清空位置环状态（切停机/收尾时用） */
static void Ammo_TriggerResetCtrl(void)
{
    trig_pos_iout      = 0.0f;
    trig_pos_ref_valid = 0;   /* 下次进位置环时把参考位置对齐到当前实际位置，避免跳变 */
}

/** @brief 位置环计算：参考位置按目标转速推进，位置误差做 P+I，再加 Kd 阻尼 */
static int16_t Ammo_TriggerCalc(float fdb_rpm, float target_rpm)
{
    const float dt = (float)AMMO_PERIOD_MS * 0.001f;

    if (!trig_pos_ref_valid)
    {
        trig_pos_ref_rev  = trig_pos_rev_d;
        trig_pos_ref_valid = 1;
    }
    trig_pos_ref_rev += (double)target_rpm * (double)dt / 60.0;   /* 参考位置按目标转速走 */
    float pe_rev = (float)(trig_pos_ref_rev - trig_pos_rev_d);     /* 位置误差(圈) */
    trig_pos_err_rev = pe_rev;

    float lo, hi;
    Ammo_TriggerBounds(&lo, &hi);

    float iout = trig_pos_iout + trig_pos_ki * pe_rev * dt;
    if (iout > trig_pos_imax) iout = trig_pos_imax;
    if (iout < -trig_pos_imax) iout = -trig_pos_imax;
    if (iout > hi) iout = hi;
    if (iout < lo) iout = lo;

    float u = trig_pos_kp * pe_rev + iout + trig_pos_kd * (target_rpm - fdb_rpm);
    /* 输出已饱和且误差同向时不再积分，防止过冲 */
    if ((u >= hi && pe_rev > 0.0f) || (u <= lo && pe_rev < 0.0f))
    {
        iout = trig_pos_iout;
        u = trig_pos_kp * pe_rev + iout + trig_pos_kd * (target_rpm - fdb_rpm);
    }
    if (u > hi) u = hi;
    if (u < lo) u = lo;
    trig_pos_iout = iout;
    return (int16_t)u;
}

/** @brief 拨盘停机复位并下发全零电流帧 */
static void Ammo_TriggerStop(uint8_t reset_stall)
{
    (void)reset_stall;
    Ammo_TriggerResetCtrl();
    DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, 0, 0);
}

/** @brief 拨盘电流限幅后下发（CAN2 0x1FF 第 3 槽） */
static void Ammo_TriggerSendOut(int16_t out)
{
    float lo, hi;
    Ammo_TriggerBounds(&lo, &hi);
    if ((float)out > hi) out = (int16_t)hi;
    if ((float)out < lo) out = (int16_t)lo;
    DJ_124_ctrl(&hcan2, 0x1FF, 0, 0, out, 0);
}

static void Ammo_TriggerUpdate(uint8_t ammo_status)
{
    int16_t out = 0;
    static TickType_t pos_last_ms = 0;
    TickType_t now = xTaskGetTickCount();

    /* 只认 fire 的上升沿：视觉一次 fire（0->1）只打一发，fire 持续高电平不会连发 */
    uint8_t fire_now  = (data_miniPC_aim.fire == 1u) ? 1u : 0u;
    uint8_t fire_rise = (fire_now && !fire_prev) ? 1u : 0u;
    fire_prev = fire_now;

    /* 累计拨盘位置(圈)：用转速积分，不用编码器逐帧差分，避免高速时解卷绕出错 */
    {
        uint32_t dms = (uint32_t)(now - pos_last_ms);
        pos_last_ms = now;
        if (dms > 50u) dms = AMMO_PERIOD_MS;
        trig_pos_rev_d += (double)data_motor.Trigger_motor_measure.speed_rpm * (double)dms / 60000.0;
        trig_pos_rev_now = (float)trig_pos_rev_d;
    }

    /* 不在发射档，或还在摩擦轮空转等待期：拨盘不动并复位 */
    if (ammo_status != 1 || (int32_t)(now - trigger_delay_until) < 0)
    {
        Ammo_TriggerStop(0);
        trig_braking       = 0;
        trigger_shot_seen  = ammo_drop_count;
        trigger_hold_until = 0;
        trigger_firing_fb  = 0;
        return;
    }

    /* ---- 收尾后的主动刹车：把转速刹到接近 0 再全零停 ---- */
    if (trig_braking)
    {
        float rpm_b = (float)data_motor.Trigger_motor_measure.speed_rpm;
        uint32_t bt = (uint32_t)(now - trig_brake_t0_ms);
        uint32_t bms = (trig_brake_ms > 0u) ? (uint32_t)trig_brake_ms : 150u;
        float rlim = (trig_brake_rpm > 0u) ? (float)trig_brake_rpm : 80.0f;
        if (bt >= bms || (rpm_b < rlim && rpm_b > -rlim))
        {
            trig_braking = 0;
            Ammo_TriggerStop(0);            /* 停住了或超时：全零停 */
            return;
        }
        trigger_firing_fb = 0;
        {
            float brk  = -trig_brake_kd * rpm_b;   /* 还在往拨弹方向转 → 给反向电流刹车 */
            float blim = (trig_out_hi > 0.0f) ? trig_out_hi : 3000.0f;
            if (brk > blim) brk = blim;
            if (brk < -blim) brk = -blim;
            Ammo_TriggerSendOut((int16_t)brk);
        }
        return;
    }

    /* ---- 视觉 fire 单发门控（一次 fire 触发一枚，上升沿触发后锁存推完一发） ---- */
    static uint8_t    pushing        = 0;   /* 1=正在推一发 */
    static TickType_t push_start_ms  = 0;
    static double     push_start_pos = 0.0;
    static uint16_t   shot_drop_base = 0;
    static uint8_t    push_drop_seen = 0;   /* 推弹期间 3 号轮掉速超过门限（原始信号，不受屏蔽影响） */

    {
        if (!pushing)
        {
            uint8_t can_start = ((int32_t)(now - trigger_hold_until) >= 0) &&
                                fire_rise &&
                                miniPC_target_online((uint32_t)now);
            if (!can_start)
            {
                trigger_firing_fb = 0;
                trigger_shot_seen = ammo_drop_count;
                Ammo_TriggerStop(0);
                return;
            }
            /* 启动后锁存，直到这一发收尾（fire 只是短脉冲，途中掉了也要推完） */
            pushing         = 1;
            push_start_ms   = now;
            push_start_pos  = trig_pos_rev_d;
            shot_drop_base  = ammo_drop_count;
            push_drop_seen  = 0;
        }

        if (ammo_dip_now[SHOT_DETECT_INDEX] > ammo_dip_trig_rpm) push_drop_seen = 1;
        float pushed_rev = (float)(push_start_pos - trig_pos_rev_d);   /* 已推过的电机圈数（正数） */
        uint8_t got_drop = push_drop_seen || (ammo_drop_count != shot_drop_base);
        uint8_t shot_done = 0;

        /* 收尾条件：走满一齿并且确认弹已打出；没掉速就继续顶，最多多顶 1/4 齿；另加超时兜底 */
        if (got_drop && pushed_rev >= ONE_TOOTH_MOTOR_REV) shot_done = 1;
        if (pushed_rev >= ONE_TOOTH_MOTOR_REV * 1.25f)     shot_done = 1;
        if ((uint32_t)(now - push_start_ms) >= (uint32_t)trig_shot_max_push_ms) shot_done = 1;

        if (shot_done)
        {
            pushing = 0;
            trigger_hold_until = now + pdMS_TO_TICKS(trig_shot_hold_ms);
            trigger_firing_fb  = 0;
            trigger_shot_seen  = ammo_drop_count;
            if (trig_brake_en)
            {
                trig_braking     = 1;
                trig_brake_t0_ms = now;
                return;
            }
            Ammo_TriggerStop(0);
            return;
        }

        /* 推弹中：上报 firing，位置环推进 */
        trigger_firing_fb = 1;
        out = Ammo_TriggerCalc((float)data_motor.Trigger_motor_measure.speed_rpm, trig_fire_push_rpm);
        Ammo_TriggerSendOut(out);
    }
}

/* ==========================================================================
 * 九、摩擦轮辅助：复位 / 发零 / 滤波系数 / 掉速读取与计数
 * ========================================================================== */
static void Ammo_ResetController(void)
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        PID_clear(&ammo_vel_pid[i]);
        ammo_out[i] = 0;
    }
    Ammo_DropDetect_Reset();
}

static void Ammo_SendZero(void)
{
    DJ_124_ctrl(&hcan1, 0x200, 0, 0, 0, 0);
    DJ_124_ctrl(&hcan1, 0x1FF, 0, 0, 0, 0);
}

/** @brief 由截止频率算低通系数 alpha = 1 - e^(-2π·fc/fs)，频率非法时直通 */
static void Ammo_FilterUpdateCoeff(void)
{
    float fc = motor_flt_lp_fc;
    if (fc <= 0.0f || fc > MOTOR_FLT_FS_HZ * 0.5f)
        motor_flt_lp_alpha = 1.0f;
    else
        motor_flt_lp_alpha = 1.0f - expf(-2.0f * 3.14159265f * fc / MOTOR_FLT_FS_HZ);
}

/** @brief 读走中断统计的掉幅峰值并清零，同时存一份快照给门控用 */
static void Ammo_TakeDipPeak(float dip[AMMO_MOTOR_NUM])
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        dip[i] = data_motor.Ammo_motor_measure[i].speed_dip_peak;
        data_motor.Ammo_motor_measure[i].speed_dip_peak = 0.0f;
        ammo_dip_now[i] = dip[i];
    }
}

/** @brief 掉速发弹计数：超过 trig 记一发，回落到 rearm 以下安静够久才允许数下一发 */
static void Ammo_DropDetect(const float dip[AMMO_MOTOR_NUM])
{
    TickType_t now = xTaskGetTickCount();
    float      d   = dip[SHOT_DETECT_INDEX];

    if (d > ammo_dip_max[SHOT_DETECT_INDEX])
        ammo_dip_max[SHOT_DETECT_INDEX] = d;

    if (shot_armed)
    {
        if (d > ammo_dip_trig_rpm)
        {
            uint8_t allow = 1;
            if (ammo_min_interval_ms > 0 &&
                (int32_t)(now - last_shot_tick) < (int32_t)pdMS_TO_TICKS(ammo_min_interval_ms))
                allow = 0;

            if (allow)
            {
                for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++) ammo_dip_peak[i] = dip[i];
                ammo_drop_count++;
                ammo_shot_total++;
                ammo_shot_tick_log[ammo_shot_log_idx & 31u] = (uint32_t)now;
                ammo_shot_dip_log[ammo_shot_log_idx & 31u]  = d;
                ammo_shot_log_idx++;
                last_shot_tick = now;
                ammo_dbg_dip   = d;
                ammo_dbg_tick  = now;
            }
            shot_armed        = 0;   /* 不管是否记账，都先等回落 */
            rearm_quiet_since = 0;
        }
    }
    else
    {
        if (d > ammo_dip_max[SHOT_DETECT_INDEX] && d > ammo_dbg_dip)
            ammo_dbg_dip = d;

        if (d > ammo_dip_rearm_rpm)
            rearm_quiet_since = 0;
        else if (rearm_quiet_since == 0)
            rearm_quiet_since = now;
        else if ((int32_t)(now - rearm_quiet_since) >= (int32_t)pdMS_TO_TICKS(ammo_rearm_quiet_ms))
            shot_armed = 1;
    }
}

/** @brief 刚切到发射档：开空转屏蔽，清发弹记录 */
static void Ammo_DropDetect_Arm(void)
{
    detect_blank_until = xTaskGetTickCount() + pdMS_TO_TICKS(ammo_arm_blank_ms);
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

/** @brief 停机：清发弹计数和掉幅记录 */
static void Ammo_DropDetect_Reset(void)
{
    for (uint8_t i = 0; i < AMMO_MOTOR_NUM; i++)
    {
        ammo_dip_peak[i] = 0.0f;
        data_motor.Ammo_motor_measure[i].speed_dip_peak = 0.0f;
    }
    ammo_drop_count   = 0;
    shot_armed        = 1;
    rearm_quiet_since = 0;
    last_shot_tick    = 0;
}
