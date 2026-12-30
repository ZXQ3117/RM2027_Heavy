#ifndef CM_REMOTE_H
#define CM_REMOTE_H
#include <stdint.h>

/* 版本化 SWD 运行中邮箱（GUI/climb_remote.py 通过 CMSIS-DAP 写入/读取）
 * 写入侧：magic=CM_DAP_MAGIC, input(word), config(word), seq(可选)
 * 板端每拍校验 input 前后一致 + magic；重复序号帧不刷新心跳（由 cm_keyboard 处理）
 * 状态字（板端写 status）：bit0..2 mode, bit3..5 stage, bit6..9 fault, bit10..12 end,
 * bit13 safe_hold, bit14 paused, bit15 armed, bit16 held, bit17 track_en, bit18 leg_en,
 * bit19..20 wheel_mode, bit21 wheel_fault, bit22 mh_temp_fault, bit23 hi-res on。 */
#define CM_DAP_MAGIC 0x434C4D32u
typedef struct {
    volatile uint32_t magic;
    volatile uint32_t input;
    volatile uint32_t config;
    volatile uint32_t status;
    volatile uint32_t seq;
    volatile uint32_t cmd; /* bit16..31=0x434D 命令魔数; bit8..15 序号; bit0..7: 1=复位失能z, 2=急停e */
    /* TASK-027第11节 step_can2_no_50w 追加只读诊断字段(旧字段偏移不变)：
     * stage_info: bit0..2 result, bit3..6 reject, bit7..14 result_seq, bit15..22 latency_ms,
     *             bit23..26 req_code (0xF=G确认)
     * power_info: bit0 valid,1 bypass,2 virtual,3 over_limit,4 over_work,5 meas_present,
     *             6 meas_conflict,7 model_valid,8 meas_valid,9 meas_fresh,
     *             bit16..23 advised_scale%, bit24..31 actual_output_scale% */
    volatile uint32_t stage_info;
    volatile uint32_t power_info;
} CmDapMailbox;
#define CM_CMD_MAGIC_HI 0x434D0000u
#define CM_CMD_RESET 1u
#define CM_CMD_ESTOP 2u
#define CM_CMD_IMU_ZERO 3u
#endif
