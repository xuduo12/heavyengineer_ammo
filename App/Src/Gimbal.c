/**
  * @file  Gimbal.c
  * @brief 云台控制：三个达妙电机（CAN2），位置控制 + BACK 自瞄
  *
  * 电机：0x1 = Pit[0] 俯仰(pitch)，0x2 = Pit[1] 俯仰从电机（记角度限制档位），0x3 = Pit[2] 偏航(yaw)。
  * 档位来自遥控器 GIMBAL_RC.status_gimbal（0=停 1=BACK 后向 2=FRONT 前向）。
  * 每 5ms 跑一次（200Hz）；每发一帧 MIT 控制后 osDelay(1)。
  *
  * 自瞄模式（GIMBAL_USE_AIM=1）：上位机经 USART1 以绝对角（rad，编码器坐标）下发 yaw/pitch
  * 与 fire 请求（协议见 Library/Inc/UART_miniPC.h）。BACK 档识别到装甲板后平滑切入自瞄，
  * 位置环为 MIT 位置控制（kp/kd + 重力前馈 LUT + pitch 门限积分）；编译/运行时可选 SMC 滑模
  * 力控（aim_smc_en）。本文件只消费上位机下发的 fire 请求；真正推弹门控在 Ammo.c。
  * 文档：docs/云台控制.md（控制链路/参数/标定/安全限位）。
  */
#include "Gimbal.h"
#include "cmsis_os.h"
#include "struct_typedef.h"
#include "motor.h"
#include "UART_miniPC.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include <math.h>

/* 机械限位与固定目标位置（弧度） */
#define PITCH_POS_MIN     0.8019f      /* 0x1 位置下限 */
#define PITCH_POS_MAX     1.34718f      /* 0x1 位置上限 */
#define YAW_POS_MIN       (-0.74865f)   /* 0x3 右侧极限 */
#define YAW_POS_MAX       1.0523f      /* 0x3 左侧极限 */

#define PITCH_FRONT_POS    (-0.02575f)  /* FRONT / BACK2FRONT 的 0x1 目标 */
#define PITCH_FRONT02_POS  (-0.00858f)  /* FRONT / BACK2FRONT 的 0x2 目标 */
#define PITCH_BACK_POS     1.25f        /* 0x2 后向档位固定目标 */
#define PITCH_F2B01_POS    1.15988f     /* FRONT2BACK 的 0x1 目标 */
#define B2F_RATE           0.5f         /* BACK2FRONT 过渡目标角斜坡速度(rad/s) */
#define F2B_RATE           0.35f        /* FRONT2BACK 过渡目标角斜坡速度(rad/s)，改小则翻转更慢（2026-12-29 新增） */

/* 过渡态到位判定门限（看 0x2 电机位置） */
#define F2B_DONE_POS      1.1f          /* FRONT2BACK: pos1 > 1.1 即到达 BACK */
#define B2F_DONE_POS      0.01f         /* BACK2FRONT: pos1 < 0.01 即到达 FRONT */

/* 节拍、前馈与方向参数 */
#define GIMBAL_PERIOD_MS  5             /* 控制周期 5 ms -> 200 Hz（与 DM MIT 一发一收匹配） */
#define AIM_PERIOD_S      (GIMBAL_PERIOD_MS * 0.001f)
#define MIT_TORQ_SAFE_MAX 9.8f          /* DM 力矩编码 ±10 Nm，限幅留余量防 uint 溢出 */

/* 各模式 MIT 增益与力矩（按用途命名，避免 "500/5.0" 这类无意义名字） */
#define PITCH_AIM_KP       250.0f       /* FRONT / BACK 自瞄等 pitch 位置环，与 aim_pitch_kp 初值一致 */
#define PITCH_FRONT_KD     4.4f
#define YAW_FRONT_KP       200.0f
#define YAW_FRONT_KD       0.5f
#define PITCH_F2B_KP       100.0f       /* FRONT2BACK pitch 位置环 */
#define PITCH_F2B_KD       1.0f
#define PITCH02_F2B_KP     50.0f        /* FRONT2BACK 0x2 位置环 */
#define PITCH02_F2B_KD     3.0f
#define YAW_F2B_KP         400.0f
#define YAW_F2B_KD         0.5f
#define PITCH02_HOLD_KP    500.0f       /* ZERO / BACK / 过渡态 0x2 保持位 */
#define PITCH02_HOLD_KD    5.0f
#define PITCH02_STOW_KP    300.0f       /* FRONT / BACK2FRONT 0x2 位置环 */
#define PITCH02_STOW_KD    5.0f
#define MIT_TORQ_BACK02    4.5f         /* BACK 手动时 0x2 力矩 */
#define MIT_TORQ_BACK02_AIM 3.8f        /* BACK 自瞄 / ZERO 时 0x2 力矩 */
#define MIT_TORQ_FRONT02   (-1.8f)      /* FRONT / BACK2FRONT 的 0x2 力矩 */
#define MIT_TORQ_F2B01     (-1.5f)      /* FRONT2BACK 的 0x1 力矩 */
#define MIT_TORQ_F2B02     0.8f         /* FRONT2BACK 的 0x2 力矩 */

/* 自瞄方向 / 前馈 / 平滑参数 */
#define AIM_PITCH_GRAV    (-7.5f)       /* 固定重力前馈(Nm)，标定表关闭或标定期间使用 */
#define AIM_YAW_SIGN       1.0f         /* 绝对角方向系数（与编码器同向；反相改 -1） */
#define AIM_PITCH_SIGN     1.0f
#define AIM_FADE_MS        250u         /* 进入自瞄平滑切入时长(ms)，0 为关闭 */
#define AIM_RELEASE_HOLD_MS 200u        /* 目标标志消失后保持自瞄的防抖时间(ms) */

/* ===== 滑模力控（SMC）开关：1=SMC 自瞄，0=原 MIT 位置环（默认 0，保留原路径便于回退） =====
 * 离线仿真（tools/smc_vs_mit_sim.py，trace 回归 J_yaw≈0.25, b_yaw≈5.2）：
 *   yaw 跟踪 RMS 0.27°→0.04°，2N·m/5Hz 扰动 RMS 0.42°→0.06°；pitch 阶跃 0.026°→0.009°
 * 推荐参数：lam=20, K=6, phi=0.10（yaw/pitch 共用，pitch 积分沿用原门限积分项） */
#ifndef GIMBAL_AIM_SMC_MODE
#define GIMBAL_AIM_SMC_MODE   0
#endif

/* 重力前馈表节点：9 点，起始 0.82 rad，间距 0.06 rad，覆盖 0.82~1.30 rad
 * （覆盖当前 0x1 机械行程 0.8019~1.347 rad；2026-12-30 由旧 X0=0.40 改来，旧表在行程下限
 * 超限导致标定中止）。有/无摩擦轮反馈各一张表，见 GravFricFbOk()。 */
#define GRAV_TAB_N        9
#define GRAV_TAB_X0       0.82f
#define GRAV_TAB_DX       0.06f

/* 限幅宏：先把上下限求值一次，避免三目重复求值 */
static float clampf(float v, float lo, float hi) { return v > hi ? hi : (v < lo ? lo : v); }

static uint32_t f2b_t0_ms = 0;      /* FRONT2BACK 过渡开始时刻（供目标角斜坡使用） */
static float    f2b_p0, f2b_p1;     /* FRONT2BACK 过渡开始时的 0x1/0x2 角度 */

extern data_motor_t data_motor;
extern data_rc_t    data_rc;
extern CAN_HandleTypeDef hcan2;

gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;
volatile uint32_t gimbal_fb_cnt[3] = {0, 0, 0};  /* 0x1/0x2/0x3 达妙反馈帧计数（CAN 中断累加） */

#if GIMBAL_USE_AIM
float aim_yaw, aim_pitch;
float aim_start_yaw, aim_start_pitch;
float aim_acc_yaw, aim_acc_pitch;

volatile float aim_yaw_kp         = 270.0f;
volatile float aim_yaw_kd         = 2.0f;
volatile float aim_pitch_kp       = 500.0f;
volatile float aim_pitch_kd       = 2.8f;
volatile float aim_pitch_int_ki   = 50.0f;   /* 0 = 关闭积分 */
volatile float aim_pitch_int_min  = -2.2f;  /* 负向限幅保证 GRAV+int > -10 Nm */
volatile float aim_pitch_int_max  = 4.0f;
volatile float aim_pitch_int_gate = 0.03f;  /* 超门限冻结积分防过冲 */
volatile float aim_pitch_int_out  = 0.0f;

/* SMC 参数（全部 online 可调；模型 J/b 来自 trace 回归，只影响名义等效控制项） */
volatile float aim_smc_lam = 20.0f;         /* 滑模面斜率 λ (1/s) */
volatile float aim_smc_K   = 6.0f;          /* 切换增益 (Nm) */
volatile float aim_smc_phi = 0.10f;         /* 边界层厚度 */
volatile float aim_smc_J   = 0.25f;         /* 惯量估计 kg·m²（yaw） */
volatile float aim_smc_Jp  = 0.05f;         /* pitch 惯量估计 */
volatile float aim_smc_b   = 5.2f;          /* 阻尼估计 N·m·s/rad */
volatile float aim_smc_fc  = 0.30f;         /* 速度反馈一阶低通系数（每拍 200Hz） */
static float  aim_smc_vel_y = 0.0f, aim_smc_vel_p = 0.0f;
static float  aim_smc_ref_y = 0.0f, aim_smc_ref_p = 0.0f;
static float  aim_smc_refvy = 0.0f, aim_smc_refvp = 0.0f;
static uint8_t aim_smc_init = 0;
/* 运行时开关：0=MIT 位置环（与改前完全一致），1=SMC 自瞄；初值取自编译宏 */
volatile uint8_t aim_smc_en = GIMBAL_AIM_SMC_MODE;

static uint32_t fade_t0_ms = 0;
static float fade_from_yaw, fade_from_pitch;
static uint32_t b2f_t0_ms = 0;      /* BACK2FRONT 过渡开始时刻 */
static float    b2f_p0, b2f_p1;     /* BACK2FRONT 过渡开始时的 0x1/0x2 角度 */

float pitch_grav_tab[GRAV_TAB_N] = {-1.8757f, -1.0412f, -0.4298f, 0.0751f, 0.6535f,
                                    1.2194f, 1.6460f, 1.9115f, 2.0000f};
/* 无摩擦轮 CAN 反馈（当前无头负载）专用重力前馈表：标定写入并固化于此；有反馈时才用 pitch_grav_tab */
float pitch_grav_tab_nofb[GRAV_TAB_N] = {3.2440f, 4.8159f, 5.8931f, 6.6460f, 7.2048f,
                                         5.3067f, 1.2681f, -2.3184f, -7.6996f};
volatile uint8_t pitch_grav_tab_en    = 1;
/* 重力补偿随摩擦轮 CAN 反馈选表：100ms 内收到过任一摩擦轮反馈(0x201~0x206)走有头表 pitch_grav_tab，
 * 否则走无头表 pitch_grav_tab_nofb（两表都继续给重力补偿，不再置 0）。
 * 反馈时间戳/计数在 CAN_receive.c 的接收中断里刷新。 */
extern volatile uint32_t ammo_fric_fb_last_ms;
extern volatile uint32_t ammo_fric_fb_cnt;
volatile uint32_t grav_fric_fb_timeout_ms = 100;  /* 超过该时长未收到摩擦轮 CAN 反馈视为离线(ms) */
volatile uint8_t  grav_fric_fb_ok         = 0;   /* 观测用：1=摩擦轮反馈在线(有头表)，0=离线(无头表) */

static uint8_t GravFricFbOk(void)
{
    uint32_t last = ammo_fric_fb_last_ms;
    uint8_t ok = (last != 0u && (uint32_t)(HAL_GetTick() - last) <= grav_fric_fb_timeout_ms) ? 1u : 0u;
    grav_fric_fb_ok = ok;
    return ok;
}
volatile uint8_t pitch_grav_cal_cmd   = 0;
volatile uint8_t pitch_grav_cal_state = 0;
volatile uint8_t pitch_grav_cal_step  = 0;
volatile uint8_t pitch_manual_en      = 0;
volatile float pitch_manual_target    = 1.08f;
volatile uint8_t aim_active           = 0;   /* 1=BACK 内自瞄接管，0=遥控器手动 */
/* 手动 BACK 控制参数（在线可调） */
volatile float man_pitch_kp   = 400.0f;
volatile float man_pitch_kd   = 1.0f;
volatile float man_pitch_torq = 0.0f;   /* 手动 pitch 前馈微调(Nm)，重力前馈表之外叠加 */
volatile float man_yaw_kp     = 300.0f;
volatile float man_yaw_kd     = 0.8f;
volatile float man_pitch_target = 0.0f;   /* 手动当前目标（调试可读） */
volatile float man_yaw_target   = 0.0f;
static uint32_t aim_last_true_ms      = 0;   /* 最近一次识别到装甲板的时刻(ms) */
#endif

static float   yaw_pos0   = 0.0f;    /* yaw 零点电机位置(rad) */
static uint8_t yaw_inited = 0;
#if GIMBAL_RC_SOURCE == 1
static float   gimbal_yaw_deg   = 0.0f;  /* DT7 摇杆积分偏移(deg) */
static float   gimbal_pitch_deg = 0.0f;
#endif
static float   back_pos0        = 0.0f;  /* BACK 手动模式的 pitch 基准(rad) */

/* 发一帧 MIT 位置控制并延时 1ms（vel 前馈 0；torq 限幅 ±9.8 Nm 防编码溢出） */
static void MitCtrl(uint16_t id, float pos, float kp, float kd, float torq)
{
    DM_motor_MIT_ctrl(&hcan2, id, pos, 0.0f, kp, kd,
                      clampf(torq, -MIT_TORQ_SAFE_MAX, MIT_TORQ_SAFE_MAX));
    osDelay(1);
}

static void Gimbal_EnableMotors(void)
{
    if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan2, 0x1);
    if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan2, 0x2);
    if (data_motor.Pit_motor_measure[2].err == 0) DM_motor_enable(&hcan2, 0x3);
}

#if GIMBAL_RC_SOURCE == 1
/* DT7 摇杆自积分偏移(deg)，ch[3]=pitch、ch[2]=yaw */
static void Gimbal_RcIntegrate(void)
{
    const RC_ctrl_t *rc = data_rc.RC_ctrl;
    if (!rc) return;
    gimbal_pitch_deg -= rc->rc.ch[3] / 1200.0f;   /* 上推变小 */
    gimbal_yaw_deg   -= rc->rc.ch[2] / 1200.0f;
}
#endif

/* 按数据源读写摇杆积分偏移(deg)，屏蔽 DT7 / VT13 差异 */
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

/* 手动 yaw 目标 = 零点 + 摇杆偏移，越界时回写钳位防积分饱和 */
static float Gimbal_YawTarget(void)
{
    if (!yaw_inited)
    {
        yaw_pos0   = data_motor.Pit_motor_measure[2].pos;
        yaw_inited = 1;
        GIMBAL_RC.angle_yaw = 0.0f;
    }
    float target = yaw_pos0 + YawStickDeg() * DEG2RAD;
    if (target > YAW_POS_MAX || target < YAW_POS_MIN)
    {
        target = clampf(target, YAW_POS_MIN, YAW_POS_MAX);
        SetYawStickDeg((target - yaw_pos0) * RAD2DEG);
    }
    return target;
}

/* 手动控制基准复位：以当前编码器角为零点、摇杆积分为 0（切换无跳变） */
static void Gimbal_ManualEnter(void)
{
#if GIMBAL_USE_AIM
    aim_pitch_int_out = 0.0f;
#endif
    back_pos0 = data_motor.Pit_motor_measure[0].pos;
    SetPitchStickDeg(0.0f);
    yaw_pos0   = data_motor.Pit_motor_measure[2].pos;
    yaw_inited = 1;
    GIMBAL_RC.angle_yaw = 0.0f;
    SetYawStickDeg(0.0f);
}

/* 模式切换沿：进 BACK 先按手动就绪（等视觉标志再切自瞄）；其他切换将 yaw 目标归 0 */
static void Gimbal_OnModeChanged(gimbal_mode_e prev_mode)
{
    if (gimbal_mode == GIMBAL_MODE_BACK2FRONT)
    {
        b2f_t0_ms = HAL_GetTick();
        b2f_p0    = data_motor.Pit_motor_measure[0].pos;
        b2f_p1    = data_motor.Pit_motor_measure[1].pos;
    }
    if (gimbal_mode == GIMBAL_MODE_FRONT2BACK)
    {
        f2b_t0_ms = HAL_GetTick();
        f2b_p0    = data_motor.Pit_motor_measure[0].pos;
        f2b_p1    = data_motor.Pit_motor_measure[1].pos;
    }
#if GIMBAL_USE_AIM
    aim_active       = 0;
    aim_last_true_ms = 0;
#endif
    if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
    {
        Gimbal_ManualEnter();   /* BACK 默认手动基准，识别到装甲板后再平滑切入自瞄 */
        return;
    }

    yaw_pos0 = 0.0f;
    yaw_inited = 1;
    GIMBAL_RC.angle_yaw = 0.0f;
    SetYawStickDeg(0.0f);
}

#if GIMBAL_USE_AIM
/* 是否请求自瞄：链路在线且识别到装甲板（或重力标定进行中需接管） */
static uint8_t Gimbal_AimRequested(void)
{
    if (pitch_grav_cal_state == 1 || pitch_grav_cal_cmd == 1)
        return 1;
    return (miniPC_target_online(HAL_GetTick()) &&
            (data_miniPC_aim.flags & UART_MINIPC_FLAG_TARGET_FOUND)) ? 1u : 0u;
}

/* 切入自瞄：以当前编码器角作为平滑起点并清积分 */
static void Gimbal_AimEnter(void)
{
    aim_start_yaw   = fade_from_yaw   = data_motor.Pit_motor_measure[2].pos;
    aim_start_pitch = fade_from_pitch = data_motor.Pit_motor_measure[0].pos;
    fade_t0_ms      = HAL_GetTick();
    aim_acc_yaw     = 0.0f;
    aim_acc_pitch   = 0.0f;
    aim_pitch_int_out = 0.0f;
    /* SMC 状态复位：以当前编码器角/速度初始化，参考速度归零 */
    aim_smc_ref_y = data_motor.Pit_motor_measure[2].pos;
    aim_smc_ref_p = data_motor.Pit_motor_measure[0].pos;
    aim_smc_refvy = 0.0f;
    aim_smc_refvp = 0.0f;
    aim_smc_vel_y = data_motor.Pit_motor_measure[2].vel;
    aim_smc_vel_p = data_motor.Pit_motor_measure[0].vel;
    aim_smc_init  = 1;
    aim_active      = 1;
}

/* 滑模力控单轴力矩：s = (om - ref_v) + lam*(th - ref)，τ = ff + b*ref_v + J*lam*(om-ref_v) - K*sat(s/phi) */
static float SmcTorq(float th, float om, float ref, float ref_v, float ff,
                     float J, float b, float lam, float K, float phi)
{
    float e   = th - ref;
    float de  = om - ref_v;
    float s   = de + lam * e;
    float phi_ = phi > 1e-4f ? phi : 1e-4f;
    float sat = clampf(s / phi_, -1.0f, 1.0f);
    float tau = ff + b * ref_v + J * lam * de - K * sat;
    return clampf(tau, -MIT_TORQ_SAFE_MAX, MIT_TORQ_SAFE_MAX);
}

/* 目标角速度：对 aim 目标角做差分 + 一阶低通（系数 0.30 ≈ fc 12Hz@200Hz），并限幅防跳变冲击 */
static float SmcRefVel(float ref_now, float *prev_ref, float *ref_v)
{
    float rv = (ref_now - *prev_ref) / AIM_PERIOD_S;
    rv = clampf(rv, -12.0f, 12.0f);
    *ref_v += 0.30f * (rv - *ref_v);
    *prev_ref = ref_now;
    return *ref_v;
}

/* 自瞄目标更新：绝对角直取 / 离线跟随编码器 + 切入平滑 + 软限位 */
static void Gimbal_AimUpdate(void)
{
    if (pitch_manual_en)
    {
        aim_pitch = pitch_manual_target;            /* 手动测试只覆盖 pitch */
    }
    else if (miniPC_target_online(HAL_GetTick()))
    {
        aim_yaw   = AIM_YAW_SIGN   * data_miniPC_aim.yaw_abs;
        aim_pitch = AIM_PITCH_SIGN * data_miniPC_aim.pitch_abs;
    }
    else
    {
        aim_yaw   = data_motor.Pit_motor_measure[2].pos;
        aim_pitch = data_motor.Pit_motor_measure[0].pos;
    }

    /* 进 BACK 后 AIM_FADE_MS 内从编码器起点 smoothstep 过渡，避免手拨猛冲 */
    uint32_t el = HAL_GetTick() - fade_t0_ms;
    if (AIM_FADE_MS > 0 && el < AIM_FADE_MS)
    {
        float u = (float)el / (float)AIM_FADE_MS;
        float w = u * u * (3.0f - 2.0f * u);
        aim_yaw   = fade_from_yaw   * (1.0f - w) + aim_yaw   * w;
        aim_pitch = fade_from_pitch * (1.0f - w) + aim_pitch * w;
    }

    aim_yaw   = clampf(aim_yaw,   YAW_POS_MIN,   YAW_POS_MAX);
    aim_pitch = clampf(aim_pitch, PITCH_POS_MIN, PITCH_POS_MAX);
    aim_acc_yaw   = aim_yaw   - aim_start_yaw;
    aim_acc_pitch = aim_pitch - aim_start_pitch;
}

/* pitch 积分力矩前馈：|err|<gate 才工作，|err|>idb 时按 ki*err*dt 累加并限幅，其余情况保持当前输出不累加。
 * idb（积分保持死区）2026-12-30 04:50 由 0.005 改为 0.0001 rad（≈0.0057°）：
 * 0.005 rad(0.29°) 会把 0.11° 级静差完全冻在门外，改小后门限积分可消静差。 */
volatile float aim_pitch_int_idb  = 0.0001f;
static float PitchIntTorqUpdate(float err)
{
    if (err > -aim_pitch_int_gate && err < aim_pitch_int_gate &&
        (err > aim_pitch_int_idb || err < -aim_pitch_int_idb))
        aim_pitch_int_out = clampf(aim_pitch_int_out + aim_pitch_int_ki * err * AIM_PERIOD_S,
                                   aim_pitch_int_min, aim_pitch_int_max);
    return aim_pitch_int_out;
}

/* 按目标 pitch 角查重力前馈表（线性插值，表外取端点值不外推） */
static float PitchGravLut(float pos)
{
    if (!pitch_grav_tab_en) return AIM_PITCH_GRAV;
    const float *tab = GravFricFbOk() ? pitch_grav_tab : pitch_grav_tab_nofb;  /* 无摩擦轮信号自动用无头标定表 */
    float f = (pos - GRAV_TAB_X0) / GRAV_TAB_DX;
    int i = (int)f;
    if (i < 0) return tab[0];
    if (i >= GRAV_TAB_N - 1) return tab[GRAV_TAB_N - 1];
    float u = f - (float)i;
    return tab[i] * (1.0f - u) + tab[i + 1] * u;
}

/* 标定收尾或中止时复位状态：清积分并从当前位置做 0.25 s 平滑交还 */
static void PitchGravCalExit(uint8_t state, uint32_t now, float pos)
{
    pitch_grav_cal_cmd    = 0;
    pitch_grav_cal_state  = state;
    aim_pitch_int_out     = 0.0f;
    fade_from_pitch       = pos;
    fade_t0_ms            = now;
    aim_pitch             = pos;
}

/**
 * @brief 重力前馈轻柔自动标定：0.12 rad/s 慢斜坡，0->N-1->0 共 2N-1 个节点；
 *        每节点到位停稳后（1.2~2.4 s）平均电机力矩反馈 tor，升降两趟取均值消摩擦，
 *        结果做三点平滑写入表。误差 >0.12 rad 或收到写 2 命令立即中止。
 * @return 1=本拍由标定接管 pitch 目标与前馈，0=正常控制
 */
static uint8_t PitchGravCalStep(float pos, float vel, float tor_fb, float *torq_out)
{
    static float cal_ref, cal_sum[GRAV_TAB_N], acc_sum;
    static uint32_t node_t0;
    static uint8_t phase, acc_n, cal_cnt[GRAV_TAB_N];
    const uint8_t total_steps = 2 * GRAV_TAB_N - 1;

    uint32_t now = HAL_GetTick();
    if (pitch_grav_cal_state != 1)
    {
        if (pitch_grav_cal_cmd != 1)
        {
            if (pitch_grav_cal_cmd == 2) pitch_grav_cal_cmd = 0;
            return 0;
        }
        for (int i = 0; i < GRAV_TAB_N; i++) { cal_sum[i] = 0.0f; cal_cnt[i] = 0; }
        pitch_grav_cal_cmd   = 0;
        pitch_grav_cal_state = 1;
        pitch_grav_cal_step  = 0;
        cal_ref = pos; phase = 0;
        acc_sum = 0.0f; acc_n = 0;
        aim_pitch_int_out = 0.0f;
    }

    /* 中止：命令中止或跟踪偏差超过 0.12 rad */
    if (pitch_grav_cal_cmd == 2 || cal_ref - pos > 0.12f || pos - cal_ref > 0.12f)
    {
        PitchGravCalExit(3, now, pos);
        *torq_out = AIM_PITCH_GRAV;
        return 1;
    }

    int k = (pitch_grav_cal_step < GRAV_TAB_N)
          ? pitch_grav_cal_step : (2 * GRAV_TAB_N - 2 - pitch_grav_cal_step);
    float knot = GRAV_TAB_X0 + (float)k * GRAV_TAB_DX;

    if (phase == 0)     /* 慢斜坡接近当前节点 */
    {
        float step_v = 0.12f * AIM_PERIOD_S;
        if      (cal_ref < knot - step_v) cal_ref += step_v;
        else if (cal_ref > knot + step_v) cal_ref -= step_v;
        else { cal_ref = knot; phase = 1; node_t0 = now; acc_sum = 0.0f; acc_n = 0; }
    }
    else                /* 到位停稳后采样力矩，2.4s 推进防卡死；采样上限放开到 9.5Nm 防正力矩截断 */
    {
        uint32_t el = now - node_t0;
        if (el >= 1200u && el < 2400u && vel > -0.03f && vel < 0.03f && acc_n < 300)
        {
            acc_sum += tor_fb;
            acc_n++;
        }
        if (el >= 2400u)
        {
            float val = acc_n ? (acc_sum / (float)acc_n) : tor_fb;
            cal_sum[k] += clampf(val, -9.5f, 9.5f);
            cal_cnt[k]++;
            pitch_grav_cal_step++;
            phase = 0;

            if (pitch_grav_cal_step >= total_steps)
            {
                float avg[GRAV_TAB_N];
                for (int i = 0; i < GRAV_TAB_N; i++)
                    avg[i] = cal_cnt[i] ? (cal_sum[i] / (float)cal_cnt[i]) : AIM_PITCH_GRAV;
                for (int i = 0; i < GRAV_TAB_N; i++)
                {
                    float v = (i == 0 || i == GRAV_TAB_N - 1)
                            ? avg[i] : (0.25f * avg[i - 1] + 0.5f * avg[i] + 0.25f * avg[i + 1]);
                    pitch_grav_tab_nofb[i] = clampf(v, -9.5f, 9.5f);   /* 本流程标定无摩擦轮/无头负载表 */
                }
                PitchGravCalExit(2, now, pos);
                aim_pitch = cal_ref;
                *torq_out = PitchGravLut(pos);
                return 1;
            }
        }
    }

    aim_pitch = cal_ref;
    *torq_out = AIM_PITCH_GRAV;   /* 固定前馈下由位置环平衡 */
    return 1;
}
#endif

/* 上报编码器角(rad)与状态：DM 状态码 0/1 正常，>1 判故障 */
static void Gimbal_ReportAimState(void)
{
    extern volatile uint8_t trigger_firing_fb;   /* Ammo.c：视觉 fire 门控推弹进行中为 1 */
    uint8_t st  = (gimbal_mode != GIMBAL_MODE_ZERO) ? UART_MINIPC_ST_READY : 0;
    uint8_t flt = UART_MINIPC_FAULT_NONE;

    if (trigger_firing_fb)
        st |= UART_MINIPC_ST_FIRING;   /* status bit1：实际推弹/发弹期间为 1，供视觉记录 fire_fb_on */

    if (data_motor.Pit_motor_measure[0].err > 1 ||
        data_motor.Pit_motor_measure[1].err > 1 ||
        data_motor.Pit_motor_measure[2].err > 1)
    {
        st |= UART_MINIPC_ST_FAULT;
        flt = UART_MINIPC_FAULT_OTHER;
    }
    miniPC_set_state(data_motor.Pit_motor_measure[2].pos,
                     data_motor.Pit_motor_measure[0].pos,
                     st, flt);
}

/* 主任务 */
void Gimbal_Task(void const * argument)
{
    (void)argument;
    static uint8_t       last_status = 0;                 /* 上一拍 status_gimbal */
    static gimbal_mode_e prev_mode   = GIMBAL_MODE_ZERO;  /* 上一拍模式 */

    /* 上电先使能三路（顺序保持 1 -> 2 -> 3） */
    DM_motor_enable(&hcan2, 0x1); osDelay(1);
    DM_motor_enable(&hcan2, 0x2); osDelay(1);
    DM_motor_enable(&hcan2, 0x3); osDelay(1);

    /* 等待三路达妙反馈到位再进入控制：反馈未到前 pos=0，若拿它当基准会被
     * 软限位钳到 PITCH_POS_MIN(最高点)，导致上电瞬间云台猛抬到顶。 */
    while (gimbal_fb_cnt[0] == 0 || gimbal_fb_cnt[1] == 0 || gimbal_fb_cnt[2] == 0)
    {
        MitCtrl(0x1, 0.0f, 0.0f, 0.0f, 0.0f);
        MitCtrl(0x2, 0.0f, 0.0f, 0.0f, 0.0f);
        MitCtrl(0x3, 0.0f, 0.0f, 0.0f, 0.0f);
        osDelay(5);
    }
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1)
    {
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
            aim_pitch_int_out = 0.0f;   /* 离开 BACK 清零积分前馈（自瞄/手动共用积分） */
#endif

        /* 状态机：0x1 / 0x2 / 0x3 目标位置(rad)、kp、kd、torq 均与实测一致 */
        switch (gimbal_mode)
        {
            /* 停机：0x1、0x3 出力 0，0x2 拉在 PITCH_BACK_POS；拨杆 1 直接进 BACK，2 走 BACK2FRONT */
            case GIMBAL_MODE_ZERO:
                DM_motor_enable(&hcan2, 0x1);
                MitCtrl(0x1, 0.0f,            0.0f,        0.0f, 0.0f);
                DM_motor_enable(&hcan2, 0x2);
                MitCtrl(0x2, PITCH_BACK_POS,  PITCH02_HOLD_KP,  PITCH02_HOLD_KD, MIT_TORQ_BACK02_AIM);
                DM_motor_enable(&hcan2, 0x3);
                MitCtrl(0x3, 0.0f,            0.0f,        0.0f, 0.0f);
                if (status != last_status)
                {
                    if (status == 1)      gimbal_mode = GIMBAL_MODE_BACK;
                    else if (status == 2) gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
                break;

            /* 前向：拨杆 1 走 FRONT2BACK，0 回 ZERO */
            case GIMBAL_MODE_FRONT:
                Gimbal_EnableMotors();
                MitCtrl(0x1, PITCH_FRONT_POS,   PITCH_AIM_KP, PITCH_FRONT_KD, PitchGravLut(PITCH_FRONT_POS));
                MitCtrl(0x2, PITCH_FRONT02_POS, PITCH02_STOW_KP, PITCH02_STOW_KD, MIT_TORQ_FRONT02);
                MitCtrl(0x3, 0.19131f, YAW_FRONT_KP, YAW_FRONT_KD, 0.0f);
                if (status != last_status)
                {
                    if (status == 1)      gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                    else if (status == 0) gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* 后向：识别到装甲板 -> 自瞄接管；否则用遥控器摇杆手动控制。
             * 拨杆 2 走 BACK2FRONT，0 回 ZERO。 */
            case GIMBAL_MODE_BACK:
                Gimbal_EnableMotors();
                /* 独立重力标定入口（2026-12-30）：无需锁板进入 aim_active，也不受摩擦轮 CAN 门控拦截 */
                if (pitch_grav_cal_cmd == 1 || pitch_grav_cal_state == 1)
                {
                    float p_torq_cal = AIM_PITCH_GRAV;
                    aim_pitch_int_out = 0.0f;
                    PitchGravCalStep(data_motor.Pit_motor_measure[0].pos,
                                     data_motor.Pit_motor_measure[0].vel,
                                     data_motor.Pit_motor_measure[0].tor, &p_torq_cal);
                    MitCtrl(0x1, aim_pitch, aim_pitch_kp, aim_pitch_kd, p_torq_cal);
                    MitCtrl(0x2, PITCH_BACK_POS, PITCH02_HOLD_KP, PITCH02_HOLD_KD, MIT_TORQ_BACK02_AIM);
                    man_yaw_target = Gimbal_YawTarget();
                    MitCtrl(0x3, man_yaw_target, man_yaw_kp, man_yaw_kd, 0.0f);
                    if (status != last_status)
                    {
                        if (status == 2)      gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                        else if (status == 0) gimbal_mode = GIMBAL_MODE_ZERO;
                    }
                    break;
                }
#if GIMBAL_USE_AIM
                {
                    uint32_t now = HAL_GetTick();
                    if (Gimbal_AimRequested())
                    {
                        aim_last_true_ms = now;
                        if (!aim_active) Gimbal_AimEnter();
                    }
                    else if (aim_active &&
                             (uint32_t)(now - aim_last_true_ms) > AIM_RELEASE_HOLD_MS)
                    {
                        aim_active        = 0;
                        aim_pitch_int_out = 0.0f;
                        Gimbal_ManualEnter();   /* 目标丢失退出自瞄：手动基准接当前角 */
                    }
                }
                if (aim_active)
                {
                    Gimbal_AimUpdate();
                    float p_torq;
                    if (!PitchGravCalStep(data_motor.Pit_motor_measure[0].pos,
                                               data_motor.Pit_motor_measure[0].vel,
                                               data_motor.Pit_motor_measure[0].tor, &p_torq))
                    {
                        p_torq = PitchGravLut(aim_pitch)
                               + PitchIntTorqUpdate(aim_pitch - data_motor.Pit_motor_measure[0].pos);
                    }
                    if (aim_smc_en)
                    {
                        /* 滑模力控：kp/kd=0，力矩直接由 SMC 计算经 MIT 帧 torq 字段下发
                         * （不改通信协议；0x1=pitch、0x3=yaw 同帧） */
                        float th_p = data_motor.Pit_motor_measure[0].pos;
                        float om_p = data_motor.Pit_motor_measure[0].vel;
                        float th_y = data_motor.Pit_motor_measure[2].pos;
                        float om_y = data_motor.Pit_motor_measure[2].vel;
                        if (!aim_smc_init)
                        {
                            aim_smc_vel_p = om_p; aim_smc_vel_y = om_y;
                            aim_smc_ref_p = th_p; aim_smc_ref_y = th_y;
                            aim_smc_refvp = 0.0f; aim_smc_refvy = 0.0f;
                            aim_smc_init  = 1;
                        }
                        /* 速度反馈一阶低通（抑制编码器量化噪声进滑模面） */
                        aim_smc_vel_p += aim_smc_fc * (om_p - aim_smc_vel_p);
                        aim_smc_vel_y += aim_smc_fc * (om_y - aim_smc_vel_y);
                        float rv_p = SmcRefVel(aim_pitch, &aim_smc_ref_p, &aim_smc_refvp);
                        float rv_y = SmcRefVel(aim_yaw,   &aim_smc_ref_y, &aim_smc_refvy);
                        float tau_p = SmcTorq(th_p, aim_smc_vel_p, aim_pitch, rv_p, p_torq,
                                              aim_smc_Jp, aim_smc_b, aim_smc_lam, aim_smc_K, aim_smc_phi);
                        float tau_y = SmcTorq(th_y, aim_smc_vel_y, aim_yaw, rv_y, 0.0f,
                                              aim_smc_J, aim_smc_b, aim_smc_lam, aim_smc_K, aim_smc_phi);
                        MitCtrl(0x1, aim_pitch, 0.0f, 0.0f, tau_p);
                        MitCtrl(0x2, PITCH_BACK_POS, PITCH02_HOLD_KP, PITCH02_HOLD_KD, MIT_TORQ_BACK02_AIM);
                        MitCtrl(0x3, aim_yaw,   0.0f, 0.0f, tau_y);
                    }
                    else
                    {
                        MitCtrl(0x1, aim_pitch,       aim_pitch_kp, aim_pitch_kd, p_torq);
                        MitCtrl(0x2, PITCH_BACK_POS,  PITCH02_HOLD_KP,  PITCH02_HOLD_KD, MIT_TORQ_BACK02_AIM);
                        MitCtrl(0x3, aim_yaw,         aim_yaw_kp,   aim_yaw_kd, 0.0f);
                    }
                }
                else
#endif
                {
                    float off_deg = PitchStickDeg();
                    float lo_deg  = (PITCH_POS_MIN - back_pos0) * RAD2DEG;
                    float hi_deg  = (PITCH_POS_MAX - back_pos0) * RAD2DEG;
                    off_deg = clampf(off_deg, lo_deg, hi_deg);
                    SetPitchStickDeg(off_deg);   /* 钳回积分量，防止无限累积 */
                    man_pitch_target = back_pos0 + off_deg * DEG2RAD;
                    man_yaw_target   = Gimbal_YawTarget();
                    float p_torq = PitchGravLut(man_pitch_target) + man_pitch_torq
                                 + PitchIntTorqUpdate(man_pitch_target - data_motor.Pit_motor_measure[0].pos);
                    MitCtrl(0x1, man_pitch_target, man_pitch_kp, man_pitch_kd, p_torq);
                    MitCtrl(0x2, PITCH_BACK_POS,   PITCH02_HOLD_KP,  PITCH02_HOLD_KD, MIT_TORQ_BACK02);
                    MitCtrl(0x3, man_yaw_target,   man_yaw_kp,   man_yaw_kd, 0.0f);
                }
                if (status != last_status)
                {
                    if (status == 2)      gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                    else if (status == 0) gimbal_mode = GIMBAL_MODE_ZERO;
                }
                break;

            /* BACK -> FRONT 过渡：目标按 B2F_RATE 斜坡从进入时角度降到 FRONT 目标，
             * 配足增益与重力前馈；pos1 < B2F_DONE_POS 完成 */
            case GIMBAL_MODE_BACK2FRONT:
                Gimbal_EnableMotors();
                {
                    float step = B2F_RATE * (float)(HAL_GetTick() - b2f_t0_ms) * 0.001f;
                    float tgt0 = clampf(b2f_p0 - step, PITCH_FRONT_POS,   b2f_p0);
                    float tgt1 = clampf(b2f_p1 - step, PITCH_FRONT02_POS, b2f_p1);
                    MitCtrl(0x1, tgt0, PITCH_AIM_KP, PITCH_FRONT_KD, PitchGravLut(tgt0));
                    MitCtrl(0x2, tgt1, PITCH02_STOW_KP, PITCH02_STOW_KD, MIT_TORQ_FRONT02);
                }
                MitCtrl(0x3, 0.19131f, YAW_FRONT_KP, YAW_FRONT_KD, 0.0f);
                if (pos1 < B2F_DONE_POS ||
                    fabsf(data_motor.Pit_motor_measure[0].pos - PITCH_FRONT_POS) < 0.02f)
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
                {
                    /* 2026-12-29: 目标角由阶跃改为按 F2B_RATE 匀速斜坡插值（0x1/0x2 同步到位），降低翻转速度；原 KP/KD/前馈不变 */
                    float span = PITCH_F2B01_POS - f2b_p0;
                    float u    = (span > 0.05f) ? (F2B_RATE * (float)(HAL_GetTick() - f2b_t0_ms) * 0.001f / span) : 1.0f;
                    if (u > 1.0f) u = 1.0f;
                    float tgt0 = f2b_p0 + u * (PITCH_F2B01_POS - f2b_p0);
                    float tgt1 = f2b_p1 + u * (PITCH_BACK_POS - f2b_p1);
                    MitCtrl(0x1, tgt0, PITCH_F2B_KP,   PITCH_F2B_KD,   MIT_TORQ_F2B01);
                    MitCtrl(0x2, tgt1, PITCH02_F2B_KP, PITCH02_F2B_KD, MIT_TORQ_F2B02);
                }
                MitCtrl(0x3, 0.19131f, YAW_F2B_KP, YAW_F2B_KD, 0.0f);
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

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(GIMBAL_PERIOD_MS));  /* 严格 5ms/200Hz */
    }
}
