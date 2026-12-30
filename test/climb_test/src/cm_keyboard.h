#ifndef CM_KEYBOARD_H
#define CM_KEYBOARD_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-027 电脑键鼠SWD输入（沿用 32 位按键布局）
 * word: bit0..10 W/S/A/D/Shift/Ctrl/Q/E/R/F/Space; bit11 ARM(T); bit12..14 档位(1=四轮,2=履带+腿,4=行走,5=爬坡);
 *       bit15 CONFIRM(G 单次确认); bit16..23 鼠标dx(int8); bit24..31 帧序号。
 * config(旧版0xB7): bit0..2 速度档(0..6); bit3..5 力矩档(0=0.5,1=1.0,2=1.5,3=2.0 N·m);
 *         bit6..23 保留0; bit24..31 版本 0xB7。
 * config(step_can2_no_50w 0xB8): bit0..2 速度档; bit3..5 力矩档(模式5最高档4.0 N·m);
 *         bit6..8 单次阶段请求(0=无,1=A,2=B,4=D,5=E,6=F,7=冲突); bit9..15 请求序号;
 *         bit16..23 保留0; bit24..31 版本0xB8。模式5: A/B/D/E/F选阶段,R伸腿,
 *         word K_A/K_D=左右箭头横移, K_E=V右转, K_F=下箭头收腿, K_Q=Q左转。 */
enum {
    CM_K_W = 1, CM_K_S = 2, CM_K_A = 4, CM_K_D = 8,
    CM_K_SHIFT = 16, CM_K_CTRL = 32,
    CM_K_Q = 64, CM_K_E = 128, CM_K_R = 256, CM_K_F = 512,
    CM_K_SPACE = 1024, CM_K_ARM = 2048, CM_K_CONFIRM = 32768
};
#define CM_CONFIG_VERSION 0xB7u
#define CM_CONFIG_VERSION_STEP 0xB8u
#define CM_KEY_TIMEOUT_MS 100u

enum { CM_STAGE_KEY_NONE = 0, CM_STAGE_KEY_A = 1, CM_STAGE_KEY_B = 2,
       CM_STAGE_KEY_D = 4, CM_STAGE_KEY_E = 5, CM_STAGE_KEY_F = 6,
       CM_STAGE_KEY_CONFLICT = 7 };

static inline uint32_t cm_config_word(uint8_t speed_idx, uint8_t torque_idx)
{
#if defined(CM_STEP_POLICY)
    return ((uint32_t)(speed_idx & 7u)) | ((uint32_t)(torque_idx & 7u) << 3) |
           ((uint32_t)CM_CONFIG_VERSION_STEP << 24);
#else
    return ((uint32_t)(speed_idx & 7u)) | ((uint32_t)(torque_idx & 7u) << 3) |
           ((uint32_t)CM_CONFIG_VERSION << 24);
#endif
}
static inline uint32_t cm_config_word_step(uint8_t speed_idx, uint8_t torque_idx,
                                           uint8_t stage_code, uint8_t req_seq)
{
    return ((uint32_t)(speed_idx & 7u)) | ((uint32_t)(torque_idx & 7u) << 3) |
           ((uint32_t)(stage_code & 7u) << 6) | ((uint32_t)(req_seq & 0x7fu) << 9) |
           ((uint32_t)CM_CONFIG_VERSION_STEP << 24);
}

typedef struct {
    uint32_t last;
    uint32_t stamp_ms;
    uint32_t good, bad, breaks;
    uint8_t gear, speed_idx, torque_idx;
    uint8_t armed_gear, armed_speed_idx, armed_torque_idx;
    uint16_t keys;
    int8_t dx;
    bool valid, armed, held, centered, have_last, confirm_edge;
    bool prev_confirm;
    uint16_t prev_keys;
    bool have_prev_keys;
    uint8_t stage_req_code, stage_req_seq, last_stage_req_code, last_stage_req_seq;
    bool stage_req_edge;
    uint32_t stage_req_us;
} CmKeyboard;

void cm_keyboard_init(CmKeyboard *k);
void cm_keyboard_reset(CmKeyboard *k);
void cm_keyboard_sample(CmKeyboard *k, uint32_t word, uint32_t config, uint32_t now_ms);
#endif
