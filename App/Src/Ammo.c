/**
  * @file    Ammo.c
  * @brief   发射任务：6 路摩擦轮速度闭环 + 拨盘状态机（拨弹/卡弹退弹/单发间隔）+ 掉速发弹检测 + 转速补偿
  *
  * 摩擦轮（6 个，反馈 0x201~0x206，CAN1）：下标 [0..5] 依次为
  *   ammo2up(0x201)/ammo2left(0x202)/ammo2right(0x203) 走 0x200 前 4 槽；
  *   ammo1up(0x204) 走 0x200 第 4 槽（发弹检测用这路）；ammo1left(0x205)/ammo1right(0x206) 走 0x1FF 前 2 槽。
  * 拨盘（1 个，反馈 0x207，CAN2）：走 0x1FF 第 3 槽。
  *
  * 发射状态 GIMBAL_RC.status_ammo：0=停转，2=同 0（预留），1=发射：
  *   摩擦轮起转；TRIGGER_DELAY_START_MS 内拨盘不动，之后按射速推进并在每打一发后停 trig_shot_hold_ms。
  * 发弹检测：CAN 中断算"滤波转速 - 原始转速"的掉幅峰值，本任务每拍读取；
  *   掉幅 > ammo_dip_trig_rpm 记一发，回落到 rearm 以下并安静 ammo_rearm_quiet_ms 后才允许下一发计数。
  * 视觉 fire 单发门控(trig_fire_gate_en=1 默认)：fire==1 且距上次收尾满 trig_shot_hold_ms(1500ms)才推一发；
  *   推完(掉速计数+1 或走完一齿或超时兜底)即切 IDLE 全零停满 1.5s，任一条件不满足立即停住。推弹期间上报 status bit1(FIRING)=1。
  * 拨盘控制：默认 mode=6 位置环（参考位置按射速推进，位置 P+I + 速度阻尼 Kd），电流上下限 trig_out_lo/hi
  *   默认 -16000/-300（准单向推力：推弹电流上限给到 16000 保证力矩，反向只允许微小电流避免拽回抖动）。
  *   其它可选模式（trig_ctrl_mode 在线切换）：0=增量PID 1=ADRC 2=位置PI 3=滑模 5=前馈+比例 7=S曲线按齿步进。
  * 转速补偿：每发把设定值加 ammo_comp_step，超窗口无弹则清零。
  */
#include "Ammo.h"
#include "chassis.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "VT13_rc_ctrl.h"
#include "Gimbal.h"      /* GIMBAL_RC 遥控器数据源宏（status_ammo / status_gimbal） */
#include "math.h"
#include "ADRC.h"
#include "UART_miniPC.h"   /* data_miniPC_aim.fire / miniPC_target_online / UART_MINIPC_ST_* */

/* ==========================================================================
 * 日常常改参数：拨盘转速 + 摩擦轮基准转速/方向
 * ========================================================================== */

/* ==================== 拨盘射速宏（按 6 个齿位给 6 个独立射速，单位：发/秒） ====================
 * 六齿拨盘：每转 1 圈 = 6 个齿依次拨过 = 6 发；转速(rpm) = 射速(发/秒) × 60 / 齿数。
 * 例如：1 发/秒 -> 拨盘输出轴 10 rpm -> 经 1:19.2 减速箱折算电机目标转速 = -192 rpm（负 = 正常拨弹方向）。
 * 默认 6 个宏全部 1.0f = 一秒一发。想换某一档射速：
 *   1) 改下面 6 个宏里想用的那一个，或
 *   2) 用 TRIGGER_RPS_SELECT 指定默认生效第几个宏（1~6），或
 *   3) 在线改 trig_rps_override（发/秒，非 0 时优先用它，不用宏）。 */
#define TRIGGER_TEETH_NUM     6        /* 拨盘齿数：6 齿 */
#define TRIGGER_RPS_T1        1.0f     /* 齿位 1 射速：发/秒（默认 1 秒一发） */
#define TRIGGER_RPS_T2        1.0f     /* 齿位 2 射速：发/秒 */
#define TRIGGER_RPS_T3        1.0f     /* 齿位 3 射速：发/秒 */
#define TRIGGER_RPS_T4        1.0f     /* 齿位 4 射速：发/秒 */
#define TRIGGER_RPS_T5        1.0f     /* 齿位 5 射速：发/秒 */
#define TRIGGER_RPS_T6        1.0f     /* 齿位 6 射速：发/秒 */
#define TRIGGER_RPS_SELECT    1        /* 默认选用第几个射速宏（1~6 有效） */

/* 减速比 187:3591（= 3591/187 ≈ 19.2032，约等于 1:19.2）：CAN 反馈的 speed_rpm 是【电机轴转速】(减速箱前)，
 * 拨盘输出轴转速 = 电机转速 / (3591/187)。
 * 换算链：射速(发/秒) -> 拨盘转速 = 射速 × 60 / 6 (rpm) -> 电机轴目标转速 = 拨盘转速 × 减速比。
 * 例：1 发/秒 -> 拨盘 10 rpm -> 电机目标转速 = 10 × 19.2032 ≈ 192.03 rpm（负号 = 正常拨弹方向）。 */
#define TRIGGER_GEAR_NUM       187    /* 减速箱齿数比：输入(电机)187 齿 */
#define TRIGGER_GEAR_DEN       3591   /* 减速箱齿数比：输出(拨盘)3591 齿 */
#define TRIGGER_GEAR_RATIO     ((float)TRIGGER_GEAR_DEN / (float)TRIGGER_GEAR_NUM)  /* 减速比 = 3591/187 ≈ 19.2032 */
#define TRIGGER_DIAL_RPM_FROM_RPS(rps) ((float)(rps) * 60.0f / (float)TRIGGER_TEETH_NUM)
#define TRIGGER_RPM_FROM_RPS(rps)  (-(TRIGGER_DIAL_RPM_FROM_RPS(rps) * TRIGGER_GEAR_RATIO))
#define TRIGGER_RPS_DEFAULT   ((TRIGGER_RPS_SELECT == 2) ? TRIGGER_RPS_T2 : \
                               (TRIGGER_RPS_SELECT == 3) ? TRIGGER_RPS_T3 : \
                               (TRIGGER_RPS_SELECT == 4) ? TRIGGER_RPS_T4 : \
                               (TRIGGER_RPS_SELECT == 5) ? TRIGGER_RPS_T5 : \
                               (TRIGGER_RPS_SELECT == 6) ? TRIGGER_RPS_T6 : TRIGGER_RPS_T1)
#define TRIGGER_SHOOT_RPM     ((int)TRIGGER_RPM_FROM_RPS(TRIGGER_RPS_DEFAULT))  /* 正常拨弹目标转速（自动由射速算出，负值） */
#define TRIGGER_BACK_RPM      (-TRIGGER_SHOOT_RPM)  /* 卡弹退弹倒转目标转速 = 拨弹转速等值反向（正数） */
#define TRIGGER_DELAY_START_MS (4000)  /* 进发射后摩擦轮先转这么久(ms)，拨盘才启动 */

/* 摩擦轮基准转速(rpm，填正数，转向由 _SIGN 决定)；下标对应 [0]ammo2up [1]ammo2left [2]ammo2right
 * [3]ammo1up(发弹检测用) [4]ammo1left [5]ammo1right */
/* 60mm 摩擦轮，目标弹速 15 m/s：基准 rpm = 15/(π*0.06)*60 ≈ 4774.6。
 * 关系：一级(ammo1)比二级(ammo2)慢 500 rpm；每一级 up 比 left/right 快 200 rpm。
 *   二级: up 4674.6 / left,right 4774.6
 *   一级: up 4774.6 / left,right 4574.6 */
#define AMMO2UP_RPM           4474.6f   /* ammo2up    [0] 0x201 基准转速 */
#define AMMO2LEFT_RPM         4274.6f   /* ammo2left  [1] 0x202 基准转速 */
#define AMMO2RIGHT_RPM        4274.6f   /* ammo2right [2] 0x203 基准转速 */
#define AMMO1UP_RPM           4074.6f   /* ammo1up    [3] 0x204 基准转速（发弹检测看这只轮子） */
#define AMMO1LEFT_RPM         3874.6f   /* ammo1left  [4] 0x205 基准转速 */
#define AMMO1RIGHT_RPM        3874.6f   /* ammo1right [5] 0x206 基准转速 */
/* 安装方向：+1 同电机正向，-1 取反；目标转速 = SIGN * (基准 + 发数补偿) */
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
#define AMMO_ARM_BLANK_MS     3900       /* 进入发射后的空转屏蔽(ms)：原 4.5s 晚于拨盘延时启动 4s，会把第一发掉速挡掉(导致漏记+兜底多顶半齿→双发)；改 3900 在拨盘允许启动前开检测 */
#define AMMO_DETECT_MOTOR     3          /* 发弹检测用哪一路下标：3 = ammo1up(0x204) 一级上轮 */
#define AMMO_MOTOR_NUM        6          /* 摩擦轮总数量 */

#define USE_PID               1          /* 摩擦轮速度环算法：1 = 用 PID（当前生效） */
#define USE_ADRC              0          /* 摩擦轮速度环算法：1 = 用 ADRC（改这里需把上面 USE_PID 设 0） */

/* ---- 拨盘速度环 PID 与卡弹判定参数 ---- */
/* 拨盘速度环增量 PID 默认值（滤波反馈 + 状态切换清 PID，初始值待实测整定；trig_kp/ki/kd 在线可调） */
#define TRIGGER_PID_KP        5.5f     /* 拨盘速度环 Kp（增量式 + 2ms 周期，实测稳定上限附近，仅留少量阻尼） */
#define TRIGGER_PID_KI        0.1f     /* 拨盘速度环 Ki（空载实测稳定跟踪 -500rpm±30） */
#define TRIGGER_PID_KD        0.5f       /* 拨盘速度环 Kd（差分放大噪声，置 0） */
#define TRIGGER_PID_MAX_OUT   15000.0f   /* 拨盘输出电流限幅 */
#define TRIGGER_PID_MAX_IOUT  12000.0f   /* 拨盘积分限幅（0 = 不限幅） */

/* 拨盘 ADRC（一阶速度环）默认参数，供 trig_adrc_* 在线变量初始化；运行中改 volatile 变量即生效 */
#define TRIG_ADRC_W0          40.0f     /* ESO 观测器带宽(rad/s)：越大扰动估计越快，过大放大转速噪声 */
#define TRIG_ADRC_WC          15.0f     /* 控制带宽(rad/s)：u0 = wc*(v1 - z1)，对应速度环刚度 */
#define TRIG_ADRC_B0          3.0f      /* 对象增益估计：dv(rpm)/dt ≈ b0*u(电流指令)。初值参考摩擦轮并保守取值，在线整定 */
#define TRIG_ADRC_R           6000.0f   /* 跟踪微分器 TD 速度上限(rpm/s)，决定目标过渡快慢 */
#define TRIG_ADRC_H           0.002f    /* ADRC 离散步长(s)，必须与 Ammo_TriggerUpdate 周期 2ms 一致 */
#define TRIG_ADRC_OUT_MAX     10000.0f  /* ADRC 电流指令限幅 */

/* 卡弹判断：起转后先等 TRIGGER_WAIT_TICKS 拍不判卡弹；之后若转速高于 STALL_RPM
 * （拨弹方向为负转速，接近 0 说明没转起来），连续 STALL_TICKS 拍即判卡弹并退弹。
 * 所有 XXX_TICKS 单位为拍（1 拍 = AMMO_PERIOD_MS = 2ms）。 */
#define TRIGGER_WAIT_TICKS    (500 / AMMO_PERIOD_MS)  /* 起转 500ms 后再判卡弹 */
#define TRIGGER_BACK_TICKS    (500 / AMMO_PERIOD_MS)  /* 每次退弹持续 500ms */
#define TRIGGER_STALL_RPM     (-30)                   /* 转速高于 -30 rpm 视为转不动 */
#define TRIGGER_STALL_TICKS   (100 / AMMO_PERIOD_MS)  /* 连续 100ms 满足才确认卡弹 */
#define TRIGGER_STALL_MAX     3                       /* 连续卡弹退弹 3 次后停车保护 */
#define TRIGGER_SHOT_HOLD_MS  1500                    /* 打一发后停顿间隔(ms)：默认 1500，满 1.5 秒才允许打下一发（在线变量 trig_shot_hold_ms 同步） */
#define TRIGGER_FIRE_GATE_EN  1                       /* 1=按视觉 fire 门控拨弹（fire==1 且距上一发>=1.5s 才推一发）；0=恢复旧的连续拨弹逻辑 */
#define TRIG_SHOT_MAX_PUSH_MS 1200                    /* 单发最长推进时间(ms)兜底(仅安全阀)：主要收尾条件是走满一齿3.2圈；650/800 会在卡滞发半齿截断(已推到摩擦轮却停)，放大到1200给粘滑留足时间 */
#define TRIG_FIRE_PUSH_RPM   (-1000.0f)                /* 门控单发推进目标转速(电机轴rpm)：-500->-800 提速，一齿3.2圈约0.24s推完即停，仍留足力气 */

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
volatile uint16_t ammo_comp_window_ms = 6000;                                        /* 无发弹复位窗口(ms)：2000 小于单发间隔 1.9~4.8s，补偿每发都被清零导致弹着点越来越高；改 6000 覆盖正常间隔 */
volatile float    ammo_comp[AMMO_MOTOR_NUM]      = {0};                              /* 当前已累积的补偿量(rpm) */
static   TickType_t ammo_comp_last_tick = 0;                                         /* 上一次累加补偿的时刻 */

/* ---- 掉速检测门限（也可在线改） ---- */
volatile float    ammo_dip_trig_rpm    = 60.0f;  /* 掉幅大于此值(rpm) 判为打出一发：60 过滤 40 左右的噪声波动，实测单发掉幅多在 100~250 */
volatile float    ammo_dip_rearm_rpm   = 25.0f;  /* 回落重新武装门限(rpm)：须低于触发阈值但别太低，10 会导致永远重新武装不上；改 25 */
volatile uint16_t ammo_rearm_quiet_ms  = 30;     /* 掉幅持续低于回落门限这么久(ms)后重新允许计数：50->30 缩短回落等待 */
volatile uint16_t ammo_min_interval_ms = 650;    /* 相邻两发最小间隔(ms)：650 挡住一发产生两段掉速峰的重复计数（原 0 会把一发记成两发） */
volatile uint16_t ammo_arm_blank_ms    = AMMO_ARM_BLANK_MS; /* 在线可调空转屏蔽(ms) */

/* ---- 持久发弹记录（停机不清零，供事后核对「实际记到几发、每发间隔多少」） ---- */
volatile uint32_t ammo_shot_total   = 0;         /* 累计检测到的发弹数：只增，停机不清零（可在线写 0 清零） */
volatile uint32_t ammo_shot_tick_log[32];        /* 最近 32 发触发时刻(ms) 环形日志 */
volatile float    ammo_shot_dip_log[32];         /* 对应每发触发时的掉幅(rpm) */
volatile uint16_t ammo_shot_log_idx = 0;         /* 日志写入下标（每次 +1，读取时按下标 %32 或 &31 取） */

/* ---- 最新一拍取走的掉幅峰值快照（供门控直接用原始掉速判定「弹已进轮」，不依赖计数屏蔽） ---- */
static float      ammo_dip_now[AMMO_MOTOR_NUM] = {0};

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
static ADRC_type_def   trigger_adrc;                                           /* 拨盘速度环 ADRC（一阶） */
static const fp32      trigger_pid_param[3] = {TRIGGER_PID_KP, TRIGGER_PID_KI, TRIGGER_PID_KD};  /* 初始值，运行中由 trig_kp/ki/kd 覆盖 */
static trigger_state_e trigger_state     = TRIGGER_IDLE;
static uint16_t        trigger_ticks     = 0;     /* 当前状态已运行拍数 */
static uint16_t        trigger_stall_n   = 0;     /* 连续满足"转不动"的拍数 */
static uint16_t        trigger_stall_cnt = 0;     /* 累计卡弹退弹次数 */
static uint16_t        trigger_shot_seen = 0;     /* 已响应的发弹计数（掉速检测 ammo_drop_count） */
volatile float         trig_kp = TRIGGER_PID_KP;  /* 在线可调：拨盘速度环 Kp */
volatile float         trig_ki = TRIGGER_PID_KI;  /* 在线可调：拨盘速度环 Ki */
volatile float         trig_kd = TRIGGER_PID_KD;  /* 在线可调：拨盘速度环 Kd */
static TickType_t      trigger_hold_until = 0;    /* 打出一发后的拨盘暂停截止时刻 */
static float           trig_pi_integ      = 0.0f; /* 位置式 PI 的积分电流累加量 */
static float           trig_smc_integ     = 0.0f; /* 复合滑模 PI+SMC 的积分电流累加量 */

/* ---- 射速在线指定（优先于 6 个宏） ---- */
volatile float    trig_rps_override  = 0.0f;    /* 在线射速(发/秒)：>0 时优先用它代替宏；0=使用顶部 TRIGGER_RPS_* 宏 */
volatile uint16_t trig_shot_hold_ms  = TRIGGER_SHOT_HOLD_MS; /* 打一发后停住时间(ms)：默认 1500，期间拨盘 IDLE 全零不动 */
volatile uint8_t  trig_fire_gate_en  = TRIGGER_FIRE_GATE_EN; /* 1=fire==1 且冷却满才推一发（默认），0=旧连续拨弹 */
volatile uint8_t  trigger_firing_fb  = 0;                    /* 上报视觉的 firing 状态（Gimbal_ReportAimState 用它置 status bit1） */
volatile uint16_t trig_shot_max_push_ms = TRIG_SHOT_MAX_PUSH_MS; /* 单发推进兜底上限(ms) */
volatile float    trig_fire_push_rpm = TRIG_FIRE_PUSH_RPM;   /* 门控单发推进转速(电机轴rpm,负=拨弹)：保证推弹有力且一齿迅速走完 */

/* ---- 单发收尾主动刹车（在线可调）：收尾不直接给 0 电流，先按转速反向给刹车电流，把惯性滑行刹停再全零停 ----
 * 原因(实测 cap_fast6 第4发双发)：收尾全零后拨盘靠惯性继续滑 0.1~0.9 圈(每发不等)，累积过冲把下一发预推进摩擦轮，
 * 下一次启动 0.9 圈就撞弹并带出第二颗 → 双发。刹车后每发停在 3.2 圈附近、停位固定。 */
volatile uint8_t  trig_brake_en   = 1;      /* 1=收尾启用主动刹车(默认)，0=旧行为(直接全零停) */
volatile float    trig_brake_kd   = 4.0f;   /* 刹车电流增益：out = -kd * speed_rpm (rpm<0 时输出正=反向刹车)，受 trig_out_hi 限幅 */
volatile uint16_t trig_brake_ms   = 150;    /* 最长刹车时间(ms)，超时也全零停 */
volatile uint16_t trig_brake_rpm  = 80;     /* 刹到 |speed_rpm| < 该值即认为停住，全零停 */
static   uint8_t     trig_braking      = 0;      /* 1=单发收尾后的主动刹车阶段进行中 */
static   TickType_t  trig_brake_t0_ms  = 0;      /* 刹车阶段起始时刻 */

/* ---- 拨盘控制器在线选择/调参（volatile，EmberProbe/TCL 可直接改 RAM 生效，无需重烧） ---- */
volatile uint8_t  trig_ctrl_mode     = 6;             /* 0=增量 PID，1=ADRC，2=位置式 PI，3=滑模，4/5 测试用，6=位置环（默认：低速恒速射速位置控制） */
volatile uint8_t  trig_fdb_use_raw   = 1;             /* 位置环阻尼反馈源：1=原始 speed_rpm（位置环实测最稳），0=speed_lp */
volatile float    trig_adrc_w0       = TRIG_ADRC_W0;
volatile float    trig_adrc_wc       = TRIG_ADRC_WC;
volatile float    trig_adrc_b0       = TRIG_ADRC_B0;
volatile float    trig_adrc_r        = TRIG_ADRC_R;
volatile float    trig_adrc_out_max  = TRIG_ADRC_OUT_MAX;

/* ---- 卡弹判定参数在线可调（低速位置环默认关闭退弹干扰，卡阻靠位置积分自动加力） ---- */
volatile uint8_t  trig_stall_en     = 0;                        /* 0=不卡弹退弹（位置环默认，连续恒速拨弹），1=开启退弹保护 */
volatile float    trig_stall_rpm    = (float)TRIGGER_STALL_RPM; /* 判定“转不动”的转速门限(rpm)：开启退弹时请按低速目标速度调小 */
volatile uint16_t trig_wait_ms      = TRIGGER_WAIT_TICKS * AMMO_PERIOD_MS;  /* 进 SHOOT 后多久开始判卡弹(ms) */
volatile uint16_t trig_back_ms      = TRIGGER_BACK_TICKS * AMMO_PERIOD_MS;  /* 每次退弹持续(ms) */

/* ---- 位置式 PI(mode=2) 参数与统一电流指令上限（默认 15000 与原限幅一致，减小可压粘滑摆幅） ---- */
volatile float    trig_pi_kp        = 6.0f;      /* 位置式 PI 比例增益：1 rpm 误差给多少电流指令 */
volatile float    trig_pi_ki        = 0.02f;     /* 位置式 PI 每拍积分增量系数（2ms 周期） */
volatile float    trig_pi_imax      = 3000.0f;   /* 积分项贡献电流上限 */
volatile float    trig_out_max_cmd  = 8000.0f;   /* 拨盘内部限幅参考（供 PID/ADRC 内部限幅使用） */
volatile float    trig_out_lo       = -16000.0f; /* 电流指令下限(拨弹最大推力)：默认 -16000 保证推弹瞬间力矩充足(原 -8000 推弹力不够) */
volatile float    trig_out_hi       = 3000.0f;   /* 电流指令上限(反向刹车最大值)：+3000 允许位置环在空转超速时适度刹车稳住每齿间隔(设 -300 则一直在推、从不刹车，导致发射间隔不均) */

/* ---- 复合滑模(mode=3: PI + 边界层tanh滑模项) 参数，及通用电流抖动 dither（默认关闭） ---- */
volatile float    trig_smc_kp       = 3.0f;     /* 比例项增益（电流/rpm） */
volatile float    trig_smc_ki       = 0.01f;    /* 积分每拍增量系数（2ms 周期） */
volatile float    trig_smc_ks       = 2000.0f;  /* 滑模切换幅值 Ks：最大额外推力（电流单位，±Ks 有界） */
volatile float    trig_smc_phi      = 100.0f;   /* 边界层宽度(rpm)：越小越接近理想滑模，越小越容易抖振 */
volatile float    trig_dither_amp   = 0.0f;     /* 电流抖动幅值（0=关闭，默认 0） */
volatile float    trig_dither_hz    = 30.0f;    /* 电流抖动频率(Hz) */
volatile float    trig_open_cur     = -3000.0f; /* mode 4 开环恒流值（电流指令，负=拨弹方向） */
volatile float    trig_ff_cur       = -3000.0f; /* mode 5 前馈电流（默认给维持拨弹方向的基本推力） */
volatile float    trig_ff_kp        = 1.0f;     /* mode 5 比例反馈增益（电流/rpm） */

/* ---- 位置环(mode=6) 参数：位置斜坡参考 + 位置PID（Kp 电流/圈、Ki 电流/(圈·s)、Kd 电流/rpm） ---- */
volatile float    trig_pos_kp       = 3600.0f;  /* 位置比例增益（电流/圈误差）：3000，位置一落后更快加推力(原 2000 推弹偏弱) */
volatile float    trig_pos_ki       = 9000.0f;  /* 位置积分增益（电流/(圈误差·秒)）：实测稳定值 8000 */
volatile float    trig_pos_kd       = 45.0f;    /* 速度阻尼（电流/rpm 速度误差）：35 增强超速抑制，让拨弹更匀速、每发间隔更接近设定射速 */
volatile float    trig_pos_imax     = 15000.0f;  /* 位置积分项电流上限：8000 让积分能蓄到足够推力把弹顶进摩擦轮(原 4000 太小) */
volatile float    trig_pos_err_rev  = 0.0f;     /* 观察量：当前位置误差（圈） */
volatile float    trig_step_move_ms = 300.0f;   /* 步进模式(mode 7)：每齿移动时间(ms)，其余时间停住保持位置 */
volatile uint16_t trig_step_count   = 0;        /* 观察量：已累计步进的齿数 */
volatile float    trig_pos_rev_now  = 0.0f;     /* 观察量：拨盘多圈累计位置(圈)，由 speed_rpm 积分得到 */
static   double   trig_pos_ref_rev  = 0.0;     /* 位置参考(圈, double)，按目标速度斜坡推进 */
static   double   trig_pos_rev_d    = 0.0;     /* 多圈累计位置(圈, double)，转速积分 */
/* 步进模式状态 */
static   double   trig_step_from    = 0.0;     /* 本次移动起点位置参考(圈) */
static   double   trig_step_to      = 0.0;     /* 本次移动终点位置参考(圈) */
static   uint32_t trig_step_t0_ms   = 0;       /* 本次移动开始时刻(ms) */
static   uint32_t trig_step_next_ms = 0;       /* 下一次开始步进时刻(ms) */
static   uint8_t  trig_step_phase   = 0;       /* 0=未初始化/等待起步 */
static   uint8_t  trig_pos_ref_valid = 0;
static   float    trig_pos_iout     = 0.0f;     /* 位置环积分贡献的电流 */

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
    ADRC_Init(&trigger_adrc, ADRC_VEL, TRIG_ADRC_W0, TRIG_ADRC_WC, TRIG_ADRC_B0,
              TRIG_ADRC_R, TRIG_ADRC_H, TRIG_ADRC_OUT_MAX);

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

        /* ---- 4. 过了空转屏蔽期且处于发射状态才检测发弹；屏蔽期内不检测但保留武装状态(不再强制 shot_armed=0) ---- */
        if (GIMBAL_RC.status_ammo == 1 &&
            (int32_t)(xTaskGetTickCount() - detect_blank_until) >= 0)
        {
            Ammo_DropDetect(dip_peak);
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

/** @brief 输出上下限（默认 ±trig_out_max_cmd 的逻辑由 lo/hi 显式给出，支持单向推力设置） */
static void Ammo_TriggerBounds(float *lo, float *hi)
{
    float l = trig_out_lo, h = trig_out_hi;
    if (h < l) { float t = l; l = h; h = t; }   /* 防用户把上下限写反 */
    *lo = l; *hi = h;
}

/** @brief 拨盘速度环控制器一起清零（切状态/切算法/停机时调用，防上一段输出残留） */
static void Ammo_TriggerResetCtrl(void)
{
    PID_clear(&trigger_pid);
    ADRC_Reset(&trigger_adrc);
    trig_pi_integ    = 0.0f;
    trig_smc_integ   = 0.0f;
    trig_pos_iout    = 0.0f;
    trig_pos_ref_valid = 0;   /* 下次进入位置环时把参考位置对齐到当前位置，避免跳变 */
    trig_step_phase  = 0;     /* 步进状态下次重新对齐当前位置，不补历史欠步 */
}

/** @brief 复合滑模 PI+SMC（边界层 tanh）：非线性有界推力，误差再大也不无限加力；滑模项保证对周期扰动的鲁棒性 */
static float Ammo_TriggerSMC(float e)
{
    float lo, hi, integ_lim;
    Ammo_TriggerBounds(&lo, &hi);
    integ_lim = trig_pi_imax;
    float integ = trig_smc_integ + trig_smc_ki * e;
    float phi = (trig_smc_phi > 1.0f) ? trig_smc_phi : 1.0f;   /* 边界层宽度(rpm)，防高频抖振 */
    float sw;

    if (integ > integ_lim) integ = integ_lim;
    if (integ < -integ_lim) integ = -integ_lim;
    if (integ > hi) integ = hi;
    if (integ < lo) integ = lo;

    sw = trig_smc_ks * tanhf(e / phi);                        /* 滑模切换项，输出限幅在 ±Ks 内 */
    float out = trig_smc_kp * e + integ + sw;

    /* 条件积分：饱和时不继续同向积分 */
    if ((out >= hi && e > 0.0f) || (out <= lo && e < 0.0f))
    {
        integ = trig_smc_integ;
        out = trig_smc_kp * e + integ + sw;
        if (out > hi) out = hi;
        if (out < lo) out = lo;
    }
    trig_smc_integ = integ;
    return out;
}

/** @brief 位置式 PI（带积分限幅 + 条件积分抗饱和），供粘滑负载使用：堵转时立即给出足够电流，不靠增量慢慢攒 */
static float Ammo_TriggerPI(float e)
{
    float lo, hi, integ_lim;
    Ammo_TriggerBounds(&lo, &hi);
    integ_lim = trig_pi_imax;
    float integ = trig_pi_integ + trig_pi_ki * e;   /* 每 2ms 累加一次 */
    float out;

    if (integ > integ_lim) integ = integ_lim;
    if (integ < -integ_lim) integ = -integ_lim;
    if (integ > hi) integ = hi;
    if (integ < lo) integ = lo;

    out = trig_pi_kp * e + integ;
    /* 条件积分：输出未饱和时才保留这次积分累加，防退饱和后过冲 */
    if ((out >= hi && e > 0.0f) || (out <= lo && e < 0.0f))
    {
        integ = trig_pi_integ;
        out = trig_pi_kp * e + integ;
        if (out > hi) out = hi;
        if (out < lo) out = lo;
    }

    trig_pi_integ = integ;
    return out;
}

/** @brief 当前正常拨弹目标转速(rpm，负值)：在线 trig_rps_override>0 优先，否则用顶部 6 个射速宏 */
static float Ammo_TriggerTargetRpm(void)
{
    float rps = (trig_rps_override > 0.0f) ? trig_rps_override : (float)TRIGGER_RPS_DEFAULT;
    return TRIGGER_RPM_FROM_RPS(rps);   /* -(rps*60/齿数) */
}

/** @brief 拨盘速度/位置环统一入口：按 trig_ctrl_mode 选控制器；切换算法时清状态避免突跳 */
static int16_t Ammo_TriggerCalc(float fdb_rpm, float target_rpm)
{
    static uint8_t last_mode = 0xFF;
    uint8_t mode = trig_ctrl_mode;

    if (mode != last_mode)
    {
        Ammo_TriggerResetCtrl();
        last_mode = mode;
    }

    if (mode == 1u)
    {
        ADRC_SetESOBandwidth(&trigger_adrc, trig_adrc_w0);
        ADRC_SetControllerBandwidth(&trigger_adrc, trig_adrc_wc);
        ADRC_SetB0(&trigger_adrc, trig_adrc_b0);
        trigger_adrc.td_r = (trig_adrc_r > 0.0f) ? trig_adrc_r : 1.0f;
        ADRC_SetOutMax(&trigger_adrc, trig_adrc_out_max);
        return (int16_t)ADRC_Calc(&trigger_adrc, fdb_rpm, target_rpm, 0);
    }

    int16_t out;
    if (mode == 7u)
    {
        /* ===== 按齿步进位置控制：每 1/射速 秒步进 1 齿，S 曲线(余弦)平滑到位后停住保持 ===== */
        const float dt = (float)AMMO_PERIOD_MS * 0.001f;
        float rps = (trig_rps_override > 0.0f) ? trig_rps_override : (float)TRIGGER_RPS_DEFAULT;
        if (rps <= 0.05f) rps = 0.05f;
        uint32_t period_ms = (uint32_t)(1000.0f / rps);      /* 每齿周期 = 1000/射速 */
        if (period_ms < 200u) period_ms = 200u;
        uint32_t now_ms = HAL_GetTick();

        if (trig_step_phase == 0u)
        {
            /* 从当前实际位置开始，不补欠账，立即准备第一齿 */
            trig_step_from = trig_pos_rev_d;
            trig_step_to   = trig_pos_rev_d;
            trig_pos_ref_rev = trig_pos_rev_d;
            trig_step_t0_ms  = now_ms;
            trig_step_next_ms = now_ms + period_ms;
            trig_step_phase  = 1u;
        }
        else if ((int32_t)(now_ms - trig_step_next_ms) >= 0)
        {
            /* 到点触发下一齿：步长 = 1 个齿 = (减速比/齿数) 个电机圈，方向取拨弹方向(负) */
            float step_rev = (float)TRIGGER_GEAR_RATIO / (float)TRIGGER_TEETH_NUM;
            trig_step_from = trig_step_to;
            trig_step_to   = trig_step_from - (double)step_rev;   /* 负 = 正常拨弹方向 */
            trig_step_t0_ms = now_ms;
            trig_step_next_ms += period_ms;
            if ((int32_t)(now_ms - trig_step_next_ms) >= 0)
                trig_step_next_ms = now_ms + period_ms;           /* 落后太多直接重新对齐时间 */
            trig_step_count++;
        }

        float move_ms = trig_step_move_ms;
        if (move_ms < 30.0f) move_ms = 30.0f;
        if (move_ms > (float)period_ms) move_ms = (float)period_ms;
        float el_ms = (float)(uint32_t)(now_ms - trig_step_t0_ms);
        float ratio;
        if (el_ms >= move_ms) ratio = 1.0f;                      /* 移动结束：保持终点 */
        else
        {
            float x = el_ms / move_ms;
            ratio = 0.5f * (1.0f - cosf(3.14159265f * x));       /* 余弦 S 曲线，起止速度加速度为 0 */
        }
        trig_pos_ref_rev = trig_step_from + (trig_step_to - trig_step_from) * (double)ratio;
        float pe_rev = (float)(trig_pos_ref_rev - trig_pos_rev_d);
        trig_pos_err_rev = pe_rev;

        /* 位置 PID（积分提供稳态保持力矩，Kd 用原始转速做阻尼） */
        float lo, hi;
        Ammo_TriggerBounds(&lo, &hi);
        float iout = trig_pos_iout + trig_pos_ki * pe_rev * dt;
        if (iout > trig_pos_imax) iout = trig_pos_imax;
        if (iout < -trig_pos_imax) iout = -trig_pos_imax;
        if (iout > hi) iout = hi;
        if (iout < lo) iout = lo;
        float v_ref = 0.0f;                                       /* 参考速度(rpm)：保持段为 0，移动段取 S 曲线斜率近似 */
        if (el_ms < move_ms && move_ms > 0.0f)
        {
            float x = el_ms / move_ms;
            double span = trig_step_to - trig_step_from;
            v_ref = (float)(span * (3.14159265 / 2.0) * sinf(3.14159265f * x) / (move_ms * 0.001f) * 60.0);
        }
        float u = trig_pos_kp * pe_rev + iout + trig_pos_kd * (v_ref - fdb_rpm);
        if ((u >= hi && pe_rev > 0.0f) || (u <= lo && pe_rev < 0.0f))
        {
            iout = trig_pos_iout;
            u = trig_pos_kp * pe_rev + iout + trig_pos_kd * (v_ref - fdb_rpm);
        }
        if (u > hi) u = hi;
        if (u < lo) u = lo;
        trig_pos_iout = iout;
        out = (int16_t)u;
    }
    else if (mode == 6u)
    {
        const float dt = (float)AMMO_PERIOD_MS * 0.001f;
        if (!trig_pos_ref_valid)
        {
            trig_pos_ref_rev = trig_pos_rev_d;          /* 首次进入对齐当前位置(圈) */
            trig_pos_ref_valid = 1;
        }
        trig_pos_ref_rev += (double)target_rpm * (double)dt / 60.0;  /* 参考位置按目标速度推进(圈) */
        float pe_rev = (float)(trig_pos_ref_rev - trig_pos_rev_d);      /* 位置误差(圈) */
        trig_pos_err_rev = pe_rev;

        float lo, hi;
        Ammo_TriggerBounds(&lo, &hi);
        float iout = trig_pos_iout + trig_pos_ki * pe_rev * dt;
        if (iout > trig_pos_imax) iout = trig_pos_imax;
        if (iout < -trig_pos_imax) iout = -trig_pos_imax;
        if (iout > hi) iout = hi;
        if (iout < lo) iout = lo;

        float u = trig_pos_kp * pe_rev + iout + trig_pos_kd * (target_rpm - fdb_rpm);
        /* 条件积分：饱和且同向时不累加积分 */
        if ((u >= hi && pe_rev > 0.0f) || (u <= lo && pe_rev < 0.0f))
        {
            iout = trig_pos_iout;
            u = trig_pos_kp * pe_rev + iout + trig_pos_kd * (target_rpm - fdb_rpm);
        }
        if (u > hi) u = hi;
        if (u < lo) u = lo;
        trig_pos_iout = iout;
        out = (int16_t)u;
    }
    else if (mode == 4u)
    {
        out = (int16_t)trig_open_cur;            /* 纯开环恒流诊断（target/fdb 不参与） */
    }
    else if (mode == 5u)
    {
        float e = target_rpm - fdb_rpm;
        out = (int16_t)(trig_ff_cur + trig_ff_kp * e);   /* 前馈电流 + 比例（无积分，避免堵转憋积分） */
    }
    else if (mode == 2u)
    {
        out = (int16_t)Ammo_TriggerPI(target_rpm - fdb_rpm);
    }
    else if (mode == 3u)
    {
        out = (int16_t)Ammo_TriggerSMC(target_rpm - fdb_rpm);
    }
    else
    {
        trigger_pid.Kp = trig_kp;
        trigger_pid.Ki = trig_ki;
        trigger_pid.Kd = trig_kd;
        trigger_pid.max_out = trig_out_max_cmd;   /* 内部限幅同步在线总上限，防内部多积 */
        out = (int16_t)PID_calc(&trigger_pid, fdb_rpm, target_rpm);
    }

    /* 可选电流抖动（默认 amp=0 关闭）：叠加小幅正弦电流使拨盘保持微滑动，抑制粘滑「停—冲」循环 */
    if (trig_dither_amp > 0.0f && trig_dither_hz > 0.0f)
    {
        float out_d = (float)out + trig_dither_amp *
                      sinf(6.2831853f * trig_dither_hz * ((float)HAL_GetTick() * 0.001f));
        if (out_d > trig_out_max_cmd) out_d = trig_out_max_cmd;
        if (out_d < -trig_out_max_cmd) out_d = -trig_out_max_cmd;
        out = (int16_t)out_d;
    }
    return out;
}

/** @brief 拨盘停机复位并下发全零帧（reset_stall=1 时连卡弹计数一起清零） */
static void Ammo_TriggerStop(uint8_t reset_stall)
{
    Ammo_TriggerResetCtrl();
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
/** @brief 拨盘电流指令统一限幅并下发（走 CAN2 0x1FF 第 3 槽） */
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
    int16_t    out = 0;
    static TickType_t pos_last_ms = 0;
    TickType_t now = xTaskGetTickCount();

    /* 多圈位置用转速积分(圈)：不依赖编码器逐帧差分，避免 200Hz 反馈在高速时每帧接近一圈导致解卷绕错圈 */
    {
        uint32_t dms = (uint32_t)(now - pos_last_ms);
        pos_last_ms = now;
        if (dms > 50u) dms = AMMO_PERIOD_MS;     /* 首次或异常间隔保护 */
        trig_pos_rev_d += (double)data_motor.Trigger_motor_measure.speed_rpm * (double)dms / 60000.0;
        trig_pos_rev_now = (float)trig_pos_rev_d;
    }

    /* 以下两种情况拨盘保持不转并复位：
     *   1) 非发射状态（ammo_status != 1）
     *   2) 摩擦轮起转后的 TRIGGER_DELAY_START_MS 延时内 */
    if (ammo_status != 1 || (int32_t)(now - trigger_delay_until) < 0)
    {
        Ammo_TriggerStop(1);
        trig_braking       = 0;
        trigger_shot_seen  = ammo_drop_count;
        trigger_hold_until = 0;
        trigger_firing_fb  = 0;
        return;
    }

    /* ==================== 视觉 fire 门控模式（默认启用） ====================
     * 启动必须同时满足：① fire==1（且视觉链路在线）② 距上次推弹收尾 >= trig_shot_hold_ms(1500ms)。
     * 启动后锁存推完一齿(电机3.2圈,目标转速 trig_fire_push_rpm)或掉速计数+1 或超时即收尾，切 IDLE 全零停 1.5s。 */
    if (trig_fire_gate_en)
    {
        static uint8_t  pushing          = 0;
        static TickType_t push_start_ms  = 0;
        static double   push_start_pos   = 0.0;
        static uint16_t shot_drop_base   = 0;
        static uint8_t  push_drop_seen   = 0;   /* 推弹期间摩擦轮3号轮出现过 > ammo_dip_trig_rpm 的掉速（原始信号，不受计数屏蔽影响） */
        const float one_tooth_motor_rev  = TRIGGER_GEAR_RATIO / (float)TRIGGER_TEETH_NUM;  /* 3591/187/6 ≈ 3.2005 电机圈 = 拨盘 60° = 1 齿 */

        /* ---- 收尾主动刹车阶段：推完一齿不立即全零，先按转速反向刹车把惯性刹停，再全零停 ----
         * 见 trig_brake_en 说明：防惯性滑行(0.1~0.9圈)累积过冲把下一发预推进摩擦轮 → 双发 */
        if (trig_braking)
        {
            float rpm_b = (float)data_motor.Trigger_motor_measure.speed_rpm;
            uint32_t bt = (uint32_t)(now - trig_brake_t0_ms);
            uint32_t bms = (trig_brake_ms > 0u) ? (uint32_t)trig_brake_ms : 150u;
            float rlim = (trig_brake_rpm > 0u) ? (float)trig_brake_rpm : 80.0f;
            if (bt >= bms || (rpm_b < rlim && rpm_b > -rlim))
            {
                trig_braking = 0;
                Ammo_TriggerStop(0);            /* 已停住/超时：全零停 */
                return;
            }
            trigger_firing_fb = 0;
            {
                float brk = -trig_brake_kd * rpm_b;   /* rpm<0(仍在拨弹向转) → 输出正=反向刹车 */
                float blim = (trig_out_hi > 0.0f) ? trig_out_hi : 3000.0f;  /* 刹车只用反向电流，幅值限到 +hi */
                if (brk > blim) brk = blim;
                if (brk < -blim) brk = -blim;
                Ammo_TriggerSendOut((int16_t)brk);
            }
            return;
        }

        /* 启动门控：只有【不在推弹中】时才检查 fire==1 与冷却 1.5s；一旦启动就锁存把这一齿推完。
         * 原因(实测)：视觉 fire 常为 13~29ms 短脉冲，若途中 fire 掉 0 就中止，子弹未进摩擦轮就刹车，永远发不出。 */
        if (!pushing)
        {
            uint8_t can_start = ((int32_t)(now - trigger_hold_until) >= 0) &&
                                (data_miniPC_aim.fire == 1u) &&
                                miniPC_target_online((uint32_t)now);
            if (!can_start)
            {
                trigger_firing_fb = 0;
                trigger_shot_seen = ammo_drop_count;
                Ammo_TriggerStop(0);
                return;
            }
            pushing         = 1;
            push_start_ms   = now;
            push_start_pos  = trig_pos_rev_d;
            shot_drop_base  = ammo_drop_count;
            push_drop_seen  = 0;
        }

        if (ammo_dip_now[AMMO_DETECT_MOTOR] > ammo_dip_trig_rpm) push_drop_seen = 1; /* 原始掉速超过门限=弹已进轮 */
        float pushed_rev = (float)(push_start_pos - trig_pos_rev_d);   /* 拨弹方向为负，转正得已走电机圈数 */
        uint8_t got_drop = push_drop_seen || (ammo_drop_count != shot_drop_base); /* 摩擦轮3号轮掉速=弹确实打出去了 */
        uint8_t shot_done = 0;
        /* 收尾必须同时满足：①拨盘走满一齿(约3.2005电机圈) ②摩擦轮掉速确认已射出。
         * 掉速用原始信号(push_drop_seen)直接判，不受空转屏蔽/最小间隔/重武装逻辑影响，避免漏记后多顶。
         * 走满一齿但没掉速 -> 继续往前顶，最多多顶 1/4 齿兜底(原半齿会把下一发预推半程→双发)。 */
        if (got_drop && pushed_rev >= one_tooth_motor_rev) shot_done = 1;
        if (pushed_rev >= one_tooth_motor_rev * 1.25f) shot_done = 1;   /* 多顶 1/4 齿仍无掉速的安全兜底，防预推下一发 */
        if ((uint32_t)(now - push_start_ms) >= (uint32_t)trig_shot_max_push_ms) shot_done = 1; /* 超时兜底收尾 */

        if (shot_done)
        {
            pushing = 0;
            trigger_hold_until = now + pdMS_TO_TICKS(trig_shot_hold_ms);  /* 停满 1.5s 后才允许下一发(刹车也算在冷却内) */
            trigger_firing_fb  = 0;
            trigger_shot_seen  = ammo_drop_count;
            if (trig_brake_en)
            {
                trig_braking     = 1;           /* 先主动刹车，刹停后再全零停 */
                trig_brake_t0_ms = now;
                return;
            }
            Ammo_TriggerStop(0);                /* 未启用刹车：立即 IDLE 全零停住 */
            return;
        }

        /* 推弹进行中：上报 status bit1=1（firing），位置环推进拨弹 */
        trigger_firing_fb = 1;
        {
            const float rpm_push = trig_fdb_use_raw
                                   ? (float)data_motor.Trigger_motor_measure.speed_rpm
                                   : data_motor.Trigger_motor_measure.speed_lp;
            out = Ammo_TriggerCalc(rpm_push, trig_fire_push_rpm);
        }
        Ammo_TriggerSendOut(out);
        return;
    }
    trigger_firing_fb = 0;

    /* 打一发停 N 秒(trig_shot_hold_ms)：只有当前不在暂停中时才响应新发弹计数，保证停满设定时间不被残余掉速续期 */
    if ((int32_t)(now - trigger_hold_until) >= 0)
    {
        if (trig_shot_hold_ms > 0u && ammo_drop_count != trigger_shot_seen)
        {
            trigger_shot_seen  = ammo_drop_count;
            trigger_hold_until = now + pdMS_TO_TICKS(trig_shot_hold_ms);
        }
    }
    if ((int32_t)(now - trigger_hold_until) < 0)
    {
        /* 暂停期间：直接切到 IDLE 状态发全零电流(彻底停住撒手，不保持力矩也不反向拽，防止把下一发顶出形成双发) */
        trigger_shot_seen = ammo_drop_count;
        Ammo_TriggerStop(0);   /* 内部已置 trigger_state = TRIGGER_IDLE 并下发全零电流帧 */
        return;
    }

    /* 默认用 speed_lp 反馈（与摩擦轮一致），trig_fdb_use_raw=1 可切未滤波 speed_rpm 做对比 */
    const float rpm = trig_fdb_use_raw
                      ? (float)data_motor.Trigger_motor_measure.speed_rpm
                      : data_motor.Trigger_motor_measure.speed_lp;
    const float rpm_stall = data_motor.Trigger_motor_measure.speed_lp;  /* 卡弹判据固定用滤波转速，不受控制反馈源影响 */

    switch (trigger_state)
    {
        /* 停转态：只要处于发射状态，下一拍立即转入 SHOOT */
        case TRIGGER_IDLE:
            Ammo_TriggerResetCtrl();
            out = 0;
            trigger_ticks     = 0;
            trigger_stall_n   = 0;
            trigger_stall_cnt = 0;
            trigger_state = TRIGGER_SHOOT;
            break;

        /* 正常拨弹：目标转速由顶部射速宏(或在线 trig_rps_override)换算得到 */
        case TRIGGER_SHOOT:
            out = Ammo_TriggerCalc(rpm, Ammo_TriggerTargetRpm());
            trigger_ticks++;

            /* 刚起转 WAIT 时间内不判卡弹，避免启动加速段误判；trig_stall_en=0 时整段屏蔽 */
            if (trig_stall_en &&
                trigger_ticks > (uint32_t)(trig_wait_ms / AMMO_PERIOD_MS))
            {
                if (rpm_stall > trig_stall_rpm)
                {
                    /* 目标 -1000 而实际高于 -40，说明没转起来，可能是卡弹 */
                    trigger_stall_n++;
                    if (trigger_stall_n >= TRIGGER_STALL_TICKS)
                    {
                        trigger_ticks   = 0;
                        trigger_stall_n = 0;
                        Ammo_TriggerResetCtrl();         /* 清控制器状态，防反向输出带入退弹 */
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
            out = Ammo_TriggerCalc(rpm, (float)TRIGGER_BACK_RPM);
            trigger_ticks++;

            uint32_t back_ticks_need = (trig_back_ms > 0u)
                                       ? (uint32_t)(trig_back_ms / AMMO_PERIOD_MS) : 1u;
            if (trigger_ticks >= back_ticks_need)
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
                    Ammo_TriggerResetCtrl();          /* 清控制器状态，防退弹反向输出带入拨弹 */
                    trigger_state = TRIGGER_SHOOT;
                }
            }
            break;

        default:
            trigger_state = TRIGGER_IDLE;
            out = 0;
            break;
    }

    /* 0x1FF 第 3 槽对应拨盘（反馈 0x207），其余槽填 0；统一走限幅下发 */
    Ammo_TriggerSendOut(out);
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
        ammo_dip_now[i] = dip[i];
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
                ammo_shot_total++;
                ammo_shot_tick_log[ammo_shot_log_idx & 31u] = (uint32_t)now;
                ammo_shot_dip_log[ammo_shot_log_idx & 31u]  = d;
                ammo_shot_log_idx++;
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
