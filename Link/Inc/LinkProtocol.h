/**
  * @file    LinkProtocol.h
  * @brief   应用层报文：32 字节"操控命令帧"与"实测反馈帧"
  *
  * 这一层描述板间真正要传的内容，位于 LinkTransport（只懂分片）之上。
  *
  * ---------------------------------------------------------------------------
  * 编码约定
  * ---------------------------------------------------------------------------
  *   - 多字节整数一律小端。
  *   - 浮点一律 IEEE-754 binary32（文件里有编译期检查）。
  *   - 线上格式逐字段编码，**绝不能**直接 memcpy 结构体（会带进对齐填充）。
  *
  * 为什么是 32 字节：CAN 单帧只有 8 字节，32 字节净载荷 + 2 字节 CRC 刚好切成
  * 9 个分片，在 5ms 的服务周期下约 45ms 发完一条，远小于 150ms 的控制超时，
  * 同时给后续字段扩展留了余量。
  * ========================================================================== */
#ifndef LINK_PROTOCOL_H
#define LINK_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define LINK_PROTO_VERSION 1 /**< 协议版本，不匹配直接判定非法 */
#define LINK_PROTO_SIZE 32    /**< 每帧净载荷字节数，命令与反馈相同 */

/* ==========================================================================
 * 命令帧的标志位（命令帧 byte 1）
 * --------------------------------------------------------------------------
 * 用枚举而不是一堆 #define：调试器里能看到名字，也避免位值与名字对不上。
 * ========================================================================== */
typedef enum
{
    LINK_CMD_INPUT_VALID = 1 << 0,    /**< 本帧操控数据有效（遥控器在线且已解出） */
    LINK_CMD_MOTION_ALLOWED = 1 << 1, /**< 允许底盘/云台运动（操作手已解锁） */
    LINK_CMD_STAIR_DEBUG = 1 << 2,    /**< 台阶调试：屏蔽 pitch 与鼠标纵向 */
} link_cmd_flag_t;

/* ==========================================================================
 * 反馈帧的标志位（反馈帧 byte 1）
 * --------------------------------------------------------------------------
 * 每一位表示"对应字段是可信的实测值"。没收到电机反馈时不清零，而是**不置位**，
 * 对端据此区分"没数据"和"数据恰好是 0"。
 * ========================================================================== */
typedef enum
{
    LINK_FB_YAW_READY = 1 << 0,    /**< yaw_deg 可信 */
    LINK_FB_PITCH1_READY = 1 << 1, /**< pitch1_deg 可信（0x11 上俯仰） */
    LINK_FB_PITCH2_READY = 1 << 2, /**< pitch2_deg 可信（0x12 下俯仰） */
    LINK_FB_IMU_VALID = 1 << 3,    /**< 姿态解算已收敛 */
    LINK_FB_COMPENSATING = 1 << 4, /**< 重力/摩擦补偿正在生效 */
} link_fb_flag_t;

/** 反馈帧的 fault 字段取值。 */
typedef enum
{
    LINK_FAULT_NONE = 0,   /**< 正常 */
    LINK_FAULT_LINK = 1,   /**< 链路不通或本板电机输出被全局保护关闭 */
    LINK_FAULT_DATA = 2,   /**< 本板数据本身不合法（NaN/Inf），只能发纯故障帧 */
} link_fault_t;

/* ==========================================================================
 * 操控命令帧：底盘 -> 云台（CAN ID 0x510）
 * --------------------------------------------------------------------------
 *  偏移 宽 字段            说明
 *  0    1  version         协议版本，必须等于 LINK_PROTO_VERSION
 *  1    1  flags           上面的 link_cmd_flag_t 位
 *  2    1  chassis_mode    底盘挡位 0/1/2
 *  3    1  view            观察模式 0/1/2
 *  4    2  yaw_stick       横向摇杆，-1000..+1000
 *  6    2  pitch_stick     纵向摇杆，-1000..+1000
 *  8    2  keys            键盘位图（见 remote_control.h 的 KEY_PRESSED_OFFSET_*）
 *  10   1  mouse_buttons   鼠标按键位图（低 3 位有效）
 *  11   1  ammo_mode       0=停 1=发射 2=起轮空转
 *  12   4  mouse_x_total   鼠标横向**累计**量（不是增量！接收端自行差分）
 *  16   4  mouse_y_total   鼠标纵向累计量
 *  20   4  input_sequence  发送端输入序号，单调递增
 *  24   4  input_epoch     发送端"会话号"：重启或重新上电会变化，
 *                          接收端据此丢弃跨会话的累计量差分
 *  28   2  source_age_ms   本帧数据在发送端已经积压的毫秒数
 *  30   2  raw_wheel       拨轮原始值
 * ========================================================================== */

/** 命令帧的内存表示（仅供程序内部使用，上线走 Link_EncodeInstruction）。 */
typedef struct
{
    uint8_t flags;         /**< link_cmd_flag_t 位掩码 */
    uint8_t chassis_mode;  /**< 0/1/2 */
    uint8_t view;          /**< 0/1/2 */
    uint8_t mouse_buttons; /**< 鼠标按键位图 */
    uint8_t ammo_mode;     /**< 0=停 1=发射 2=起轮 */
    int16_t yaw_stick;     /**< -1000..+1000 */
    int16_t pitch_stick;   /**< -1000..+1000 */
    int16_t raw_wheel;     /**< 拨轮原始值 */
    uint16_t keys;         /**< 键盘位图 */
    uint16_t source_age_ms;/**< 发送端积压时间 */
    uint32_t mouse_x_total;/**< 鼠标横向累计量 */
    uint32_t mouse_y_total;/**< 鼠标纵向累计量 */
    uint32_t input_sequence;/**< 输入序号 */
    uint32_t input_epoch;  /**< 会话号 */
} link_command_t;

/* ==========================================================================
 * 实测反馈帧：云台 -> 底盘（CAN ID 0x511）
 * --------------------------------------------------------------------------
 *  偏移 宽 字段                  单位/说明
 *  0    1  version               协议版本
 *  1    1  flags                 link_fb_flag_t 位
 *  2    1  view                  观察模式回显
 *  3    1  fault                 link_fault_t
 *  4    4  yaw_deg               yaw 累计角，度
 *  8    4  yaw_speed_rad_s       yaw 角速度，rad/s
 *  12   4  pitch1_deg            上俯仰电机位置，度
 *  16   4  pitch2_deg            下俯仰电机位置，度
 *  20   4  yaw_stick_rate_deg_s  yaw 摇杆速率，deg/s
 *  24   4  yaw_mouse_rate_deg_s  yaw 鼠标速率，deg/s
 *  28   4  (保留，必须为 0)
 * ========================================================================== */

/** 反馈帧的内存表示。 */
typedef struct
{
    uint8_t flags;                /**< link_fb_flag_t 位掩码 */
    uint8_t view;                 /**< 观察模式回显 */
    uint8_t fault;                /**< link_fault_t */
    float yaw_deg;                /**< yaw 累计角，度 */
    float yaw_speed_rad_s;        /**< yaw 角速度，rad/s */
    float pitch1_deg;             /**< 上俯仰位置，度 */
    float pitch2_deg;             /**< 下俯仰位置，度 */
    float yaw_stick_rate_deg_s;   /**< yaw 摇杆速率，deg/s */
    float yaw_mouse_rate_deg_s;   /**< yaw 鼠标速率，deg/s */
} link_feedback_t;

/**
  * @brief 本板实测快照（供控制任务填写）
  * @note  字段与 link_feedback_t 相同，但语义是"本板当前实测到了什么"，
  *        是**输入**；link_feedback_t 是"线上帧的内容"，是**输出格式**。
  *        分开命名是为了在代码里一眼看出数据流向。
  */
typedef link_feedback_t link_feedback_snapshot_t;

/* ==========================================================================
 * 编解码接口
 * ========================================================================== */

/**
  * @brief 编码操控命令帧
  * @param out 输出缓冲，长度 >= LINK_PROTO_SIZE；会先整体清零（尾部填充为 0）
  */
void Link_EncodeInstruction(uint8_t out[LINK_PROTO_SIZE], const link_command_t *v);

/**
  * @brief 解码操控命令帧并做完整合法性检查
  * @param data 净载荷
  * @param size 必须正好等于 LINK_PROTO_SIZE
  * @param out  输出；只有全部检查通过才被写入（失败时不改动 out）
  * @retval false 版本不符 / flags 有未定义位 / 枚举越界 / 摇杆超范围 / 指针为空
  * @note  这里"宁可拒绝也不猜测"：任何可疑字段都导致整帧作废，
  *        调用方随后会走超时路径把运动许可收回。
  */
bool Link_DecodeInstruction(const uint8_t *data, unsigned size, link_command_t *out);

/** @brief 编码实测反馈帧。 */
void Link_EncodeFeedback(uint8_t out[LINK_PROTO_SIZE], const link_feedback_t *v);

/**
  * @brief 解码并检查实测反馈帧
  * @retval false 版本/flags/保留字段不合法，或任一浮点不是有限值（NaN/Inf）
  * @note  浮点必须有限：一个 NaN 传到底盘会让底盘整条控制环变成 NaN，
  *        等于瞬间失去控制，所以两端都要拦。
  */
bool Link_DecodeFeedback(const uint8_t *data, unsigned size, link_feedback_t *out);

#endif
