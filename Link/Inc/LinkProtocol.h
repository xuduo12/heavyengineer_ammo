/**
  * @file    LinkProtocol.h
  * @brief   应用层报文定义：32 字节"操控命令帧"与"实测反馈帧"
  *
  * 这一层描述板间真正要传的内容，位于 LinkTransport（只懂分片）之上。
  *
  * ---------------------------------------------------------------------------
  * 为什么用 32 字节：CAN 单帧只有 8 字节，32 字节净载荷 + 2 字节 CRC 刚好
  * 切成 9 个分片，在 5ms 周期的服务循环下约 45ms 发完一条，
  * 远小于 150ms 的控制超时，同时给后续字段扩展留了余量。
  *
  * 编码约定：
  *   - 多字节整数一律小端。
  *   - 浮点一律 IEEE-754 binary32（文件里有 _Static_assert 保证）。
  *   - 线上格式逐字段编码，**绝不能**直接 memcpy 结构体（会带进对齐填充）。
  *
  * ---------------------------------------------------------------------------
  * 文档内记录的字节偏移均为"应用层净载荷"偏移，不含传输层的序号/分片头。
  * ========================================================================== */
#ifndef LINK_PROTOCOL_H
#define LINK_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define LINK_PROTO_VERSION 1U  /**< 协议版本，不匹配直接判定非法 */
#define LINK_PROTO_SIZE    32U /**< 每帧净载荷字节数，命令与反馈相同 */
#define LINK_PROTO_PERIOD_MS 10U /**< 约定发送周期（信息性，供对端评估新鲜度） */

/* ---- 命令帧 flags 位定义（byte 1） ---- */
#define LINK_CMD_INPUT_VALID    1U /**< bit0: 本帧操控数据有效（遥控器在线且已解出） */
#define LINK_CMD_MOTION_ALLOWED 2U /**< bit1: 允许底盘/云台运动（操作手已解锁） */
#define LINK_CMD_STAIR_DEBUG    4U /**< bit2: 台阶调试模式：屏蔽 pitch 与鼠标纵向 */

/* ---- 反馈帧 flags 位定义（byte 1） ---- */
#define LINK_FB_YAW_READY     1U  /**< bit0: yaw_deg 可信 */
#define LINK_FB_PITCH1_READY  2U  /**< bit1: pitch1_deg 可信（0x11 上俯仰） */
#define LINK_FB_PITCH2_READY  4U  /**< bit2: pitch2_deg 可信（0x12 下俯仰） */
#define LINK_FB_IMU_VALID     8U  /**< bit3: 姿态解算已收敛 */
#define LINK_FB_COMPENSATING  16U /**< bit4: 重力/摩擦补偿正在生效 */

/* ==========================================================================
 * 操控命令帧：底盘 -> 云台（CAN ID 0x510）
 * --------------------------------------------------------------------------
 *  偏移 宽 字段            说明
 *  0    1  version         协议版本，必须等于 LINK_PROTO_VERSION
 *  1    1  flags           上面的 LINK_CMD_* 位
 *  2    1  chassis_mode    底盘挡位 0/1/2
 *  3    1  view            观察模式 0/1/2
 *  4    2  yaw_stick       横向摇杆，-1000..+1000
 *  6    2  pitch_stick     纵向摇杆，-1000..+1000
 *  8    2  keys            键盘位图（见 remote_control.h 的 KEY_PRESSED_OFFSET_*）
 *  10   1  mouse_buttons   鼠标按键位图
 *  11   1  ammo_mode       0=停 1=发射 2=起轮空转
 *  12   4  mouse_x_total   鼠标横向**累计**量（不是增量！对端自行差分）
 *  16   4  mouse_y_total   鼠标纵向累计量
 *  20   4  input_sequence  发送端输入序号，单调递增，用于判新
 *  24   4  input_epoch     发送端"会话号"：重启或重新上电会变化，
 *                          接收端据此丢弃跨会话的累计量差分
 *  28   2  source_age_ms   本帧数据在发送端已经积压的毫秒数
 *  30   2  raw_wheel       拨轮原始值
 *  32       (尾部 0 填充)
 * ========================================================================== */

/** 命令帧的内存表示（仅供程序内部使用，上线走 EncodeInstruction）。 */
typedef struct
{
    uint8_t  flags;           /**< LINK_CMD_* 位掩码 */
    uint8_t  chassis_mode;    /**< 0/1/2 */
    uint8_t  view;            /**< 0/1/2 */
    uint8_t  mouse_buttons;   /**< 鼠标按键位图 */
    uint8_t  ammo_mode;       /**< 0=停 1=发射 2=起轮 */
    int16_t  yaw_stick;       /**< -1000..+1000 */
    int16_t  pitch_stick;     /**< -1000..+1000 */
    int16_t  raw_wheel;       /**< 拨轮原始值 */
    uint16_t keys;            /**< 键盘位图 */
    uint16_t source_age_ms;   /**< 发送端积压时间 */
    uint32_t mouse_x_total;   /**< 鼠标横向累计量 */
    uint32_t mouse_y_total;   /**< 鼠标纵向累计量 */
    uint32_t input_sequence;  /**< 输入序号 */
    uint32_t input_epoch;     /**< 会话号 */
} link_command_t;

/* ==========================================================================
 * 实测反馈帧：云台 -> 底盘（CAN ID 0x511）
 * --------------------------------------------------------------------------
 *  偏移 宽 字段                  单位/说明
 *  0    1  version               协议版本
 *  1    1  flags                 LINK_FB_* 位
 *  2    1  view                  观察模式回显
 *  3    1  fault                 0=正常 1=链路/输出保护 2=反馈数据不合法
 *  4    4  yaw_deg               yaw 累计角，度
 *  8    4  yaw_speed_rad_s       yaw 角速度，rad/s
 *  12   4  pitch1_deg            上俯仰电机位置，度
 *  16   4  pitch2_deg            下俯仰电机位置，度
 *  20   4  yaw_stick_rate_deg_s  yaw 遥杆速率，deg/s
 *  24   4  yaw_mouse_rate_deg_s  yaw 鼠标速率，deg/s
 *  28   4  (保留，必须为 0)
 * ========================================================================== */

/** 反馈帧的内存表示。 */
typedef struct
{
    uint8_t flags;               /**< LINK_FB_* 位掩码 */
    uint8_t view;                /**< 观察模式回显 */
    uint8_t fault;               /**< 0 正常 / 1 链路故障 / 2 数据非法 */
    float   yaw_deg;             /**< yaw 累计角，度 */
    float   yaw_speed_rad_s;     /**< yaw 角速度，rad/s */
    float   pitch1_deg;          /**< 上俯仰位置，度 */
    float   pitch2_deg;          /**< 下俯仰位置，度 */
    float   yaw_stick_rate_deg_s;/**< yaw 摇杆速率，deg/s */
    float   yaw_mouse_rate_deg_s;/**< yaw 鼠标速率，deg/s */
} link_feedback_t;

/**
  * @brief 实测反馈快照（供控制任务填写）
  * @note  命名与 LinkProtocol 里的 link_feedback_t 区分开：
  *        本结构描述"本板当前实测到了什么"，是输入；
  *        link_feedback_t 描述"线上反馈帧的内容"，是输出格式。
  */
typedef struct
{
    uint8_t flags;                /**< LINK_FB_* 就绪位 */
    uint8_t view;                 /**< 观察模式回显 */
    uint8_t fault;                /**< 0 正常 / 1 链路或输出保护 / 2 数据非法 */
    float   yaw_deg;              /**< yaw 累计角，度 */
    float   yaw_speed_rad_s;      /**< yaw 角速度，rad/s */
    float   pitch1_deg;           /**< 上俯仰位置，度 */
    float   pitch2_deg;           /**< 下俯仰位置，度 */
    float   yaw_stick_rate_deg_s; /**< yaw 摇杆速率，deg/s */
    float   yaw_mouse_rate_deg_s; /**< yaw 鼠标速率，deg/s */
} link_feedback_snapshot_t;

/* ==========================================================================
 * 编解码接口
 * ========================================================================== */

/**
  * @brief 编码操控命令帧
  * @param out 输出缓冲，必须 >= LINK_PROTO_SIZE；会先整体清零（尾部填充为 0）
  * @param v   源数据
  */
void Link_EncodeInstruction(uint8_t out[LINK_PROTO_SIZE], const link_command_t *v);

/**
  * @brief 解码操控命令帧并做完整合法性检查
  * @param data 净载荷
  * @param size 必须正好等于 LINK_PROTO_SIZE
  * @param out  输出；只有全部检查通过才被写入（失败时不改动 out）
  * @retval true  通过
  * @retval false 版本不符 / flags 有未定义位 / 枚举越界 / 摇杆超范围 / 指针为空
  * @note  这里做"宁可拒绝也不猜测"的严格检查：任何可疑字段都导致整帧作废，
  *        调用方随后会走超时路径把运动许可收回。
  */
bool Link_DecodeInstruction(const uint8_t *data, unsigned size, link_command_t *out);

/**
  * @brief 编码实测反馈帧
  * @param out 输出缓冲，必须 >= LINK_PROTO_SIZE
  * @param v   源数据
  */
void Link_EncodeFeedback(uint8_t out[LINK_PROTO_SIZE], const link_feedback_t *v);

/**
  * @brief 解码并检查实测反馈帧
  * @retval true  通过
  * @retval false 版本/flags/保留字段不合法，或任一浮点不是有限值（NaN/Inf）
  * @note  浮点必须有限：一个 NaN 传到底盘会让底盘的控制环整条输出 NaN，
  *        等于瞬间失去控制，所以两端都要拦。
  */
bool Link_DecodeFeedback(const uint8_t *data, unsigned size, link_feedback_t *out);

#endif
