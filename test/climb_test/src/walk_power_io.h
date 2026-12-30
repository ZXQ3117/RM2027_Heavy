#ifndef WALK_POWER_IO_H
#define WALK_POWER_IO_H
#include "lns_power.h"
#include <stdbool.h>
#include <stdint.h>

/* TASK-033 外部功率实测/模型标定串口行协议（纯逻辑，可主机测试）
 * 行以 '$' 起始，'\\r' 或 '\\n' 结束：
 *   $M,<V>,<I>,<P>   实测样本（须≥50Hz刷新；20ms过期由 lns_power fresh 判定）
 *   $K,<idle_w>,<b_w>,<a_w>,<c_w>,<b_d>,<a_d>,<c_d>  经实测校验的六轴模型系数
 *   $Z               清除实测样本（模型保持）
 * 非'$'且不在行内时返回 WPIO_IGNORED，不影响原有单键串口命令。 */
typedef struct {
    char buf[128];
    uint8_t len;
    bool active;
    bool model_load_allowed; /* 仅停机允许装载模型（$K）；$M/$Z不受限 */
    /* 虚拟功率源（调试占位）：$V,<watts> 启用/$V,off 关闭；明确不是实测50W证据 */
    bool virtual_enabled;
    float virtual_w;
} WalkPowerIo;

enum {
    WPIO_IGNORED = 0,
    WPIO_CONSUMED,        /* 行内字符或 '$'，已消费无需上层处理 */
    WPIO_MEAS_OK,         /* 收到有效格式的 $M 样本 */
    WPIO_MODEL_OK,        /* 收到有效 $K 模型并置 calibrated_chassis=true */
    WPIO_MEAS_CLEARED,    /* $Z */
    WPIO_REJECT_FORMAT,   /* 字段数/非数值/非有限值 */
    WPIO_REJECT_VALUES,   /* 模型系数负数等非法值 */
    WPIO_REJECT_UNKNOWN,  /* 未知命令/空行 */
    WPIO_REJECT_OVERFLOW, /* 行过长 */
    WPIO_REJECT_BUSY,     /* 非停机状态拒绝装载$K模型 */
    WPIO_VIRTUAL_ON,      /* $V,<watts> 启用虚拟功率占位 */
    WPIO_VIRTUAL_OFF      /* $V,off 关闭虚拟功率 */
};

void wpio_init(WalkPowerIo *io);
void wpio_set_model_load_allowed(WalkPowerIo *io, bool allowed);
void wpio_set_virtual(WalkPowerIo *io, bool enabled, float watts);
/* 虚拟功率源启用时合成一个"新鲜实测样本"：V=24, I=W/24, P=W；返回true表示覆盖meas */
bool wpio_virtual_sample(const WalkPowerIo *io, LnsPowerSample2 *meas, uint32_t now_us);
/* 仅更新 fresh 标志；保持 measured_valid（$Z 才清除），供 lns_power_eval 使用 */
void wpio_sample_freshness(LnsPowerSample2 *meas, uint32_t now_us);
/* 喂一个串口字符；事件发生时已更新 model/meas。now_us 用于样本时标。 */
uint8_t wpio_feed_char(WalkPowerIo *io, char ch, LnsPowerModel *model,
                       LnsPowerSample2 *meas, uint32_t now_us);
#endif
