#ifndef LNS_KEYBOARD_H
#define LNS_KEYBOARD_H

#include "lns_types.h"

/* 沿用上游 yz_keyboard 32 位输入字 + 独立配置字：
 *   bit0..10 按键（W/S/A/D/Shift/Ctrl/Q/E/R/F/Space）
 *   bit11 ARM（T 解锁；松开或 X/Esc 关停）
 *   bit12..14 profile（本专项固定 1）
 *   bit15 CONFIRM（保留不用）
 *   bit16..23 鼠标水平增量（出现即视为摇杆离中）
 *   bit24..31 帧序号
 * 配置字 v2（TASK-020，bit24..31 版本标识 0xA5；仅失能/未解锁时可改，T 解锁时锁存）：
 *   bit0..2 力矩档 0/1/2/3=0.5/1.5/2.5/3.0 N·m 单轴空载, 4=8.5 N·m 双腿承重
 *   bit3..5 速度档 0/1/2/3/4 = 0.5/1.0/1.5/0.3/0.6 rad/s（3 位）
 *   bit6..9 行程档 0..8=5/10/15/20/30/40/45/50/60°（4 位）
 *   bit10..11 模式 0=双腿, 1=仅左7, 2=仅右8
 *   bit12 单轴方向 0=伸腿(朝下垂), 1=收腿/上抬（仅单轴空载模式有效）
 *   bit13 平滑连续轨迹模式（TASK-008）
 *   bit14..23 必须为 0；bit24..31 = 0xA5 */
enum {
    LNS_YK_W = 1, LNS_YK_S = 2, LNS_YK_A = 4, LNS_YK_D = 8,
    LNS_YK_SHIFT = 16, LNS_YK_CTRL = 32,
    LNS_YK_Q = 64, LNS_YK_E = 128, LNS_YK_R = 256, LNS_YK_F = 512,
    LNS_YK_SPACE = 1024, LNS_YK_ARM = 2048, LNS_YK_CONFIRM = 32768
};
#define LNS_DAP_PROFILE 1u
#define LNS_DAP_MAGIC   0x4c534344u /* 邮箱布局不变；config 字段编码升级为 v2 */
#define LNS_DAP_CONFIG_VERSION 0xA5u
#define LNS_DAP_CONFIG_VERSION_SHIFT 24u

typedef struct {
    uint32_t magic;
    uint32_t input;
    uint32_t status;
    uint32_t config;
} LnsDapMailbox;

typedef struct {
    uint32_t last;
    uint32_t stamp_ms;
    uint32_t breaks, pauses, stick_events, good, bad;
    uint8_t gear_idx, speed_tier, travel_idx, mode, dir_retract, smooth;
    uint8_t armed_gear, armed_speed_tier, armed_travel_idx, armed_mode, armed_dir, armed_smooth;
    bool valid, armed, held, centered, have_last;
} LnsKeyboard;

static inline uint32_t lns_keyboard_config(uint8_t gear, uint8_t speed,
                                           uint8_t travel, uint8_t mode,
                                           uint8_t dir_retract)
{
    return ((uint32_t)(gear & 7u)) | ((uint32_t)(speed & 7u) << 3) |
           ((uint32_t)(travel & 15u) << 6) | ((uint32_t)(mode & 3u) << 10) |
           ((uint32_t)(dir_retract & 1u) << 12) |
           ((uint32_t)LNS_DAP_CONFIG_VERSION << LNS_DAP_CONFIG_VERSION_SHIFT);
}
static inline uint32_t lns_keyboard_config_ex(uint8_t gear, uint8_t speed,
                                              uint8_t travel, uint8_t mode,
                                              uint8_t dir_retract, uint8_t smooth)
{
    return lns_keyboard_config(gear, speed, travel, mode, dir_retract) |
           ((uint32_t)(smooth & 1u) << 13);
}

void lns_keyboard_init(LnsKeyboard *k);
void lns_keyboard_sample(LnsKeyboard *k, uint32_t word, uint32_t config,
                         uint32_t now_ms, LnsRadioIn *out);

#endif
