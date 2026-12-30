#ifndef GANTRY_MAILBOX_H
#define GANTRY_MAILBOX_H
#include "gantry_core.h"
#include <stdint.h>

#define GC_MAILBOX_MAGIC 0x4754434cu /* "GTCL" */

/* 仅供 SWD 调试器读写；所有字段 4 字节对齐连续，主机工具按同序解析。 */
typedef struct {
    uint32_t magic;
    uint32_t cmd_seq;
    uint32_t cmd;
    int32_t  arg0;
    int32_t  arg1;
    int32_t  arg2;
    uint32_t hb_seq;
    int32_t  jog_axis;
    int32_t  jog_dir;
    int32_t  jog_rpm;
    int32_t  jog_current;
    uint32_t cmd_ack_seq;
    uint32_t status;
    uint32_t state;
    uint32_t fault;
    int32_t  fault_detail;
    int32_t  sign[3];
    uint32_t zero_valid;
    int32_t  zero_counts[3];
    int32_t  pos[3];
    int32_t  raw_counts[3];
    int32_t  angle[3];
    int32_t  rpm[3];
    int32_t  current[3];
    int32_t  temp[3];
    uint32_t age_ms[3];
    int32_t  lift_low[2];
    int32_t  lift_high[2];
    int32_t  ext_low;
    int32_t  ext_high;
    uint32_t endpoint_mask;
    int32_t  lift_common_min;
    int32_t  lift_common_max;
    int32_t  ext_min;
    int32_t  ext_max;
    uint32_t limit_mask;
    int32_t  rpm_param;
    int32_t  current_param;
    int32_t  sync_limit;
    uint32_t tick_ms;
    uint32_t fb_errors;
    uint32_t tx_frames;
    uint32_t tx_done;
    uint32_t tx_fail;
    uint32_t rx_frames;
    int32_t  restore_zero[3];
    int32_t  restore_lift_low[2];
    int32_t  restore_lift_high[2];
    int32_t  restore_ext_low;
    int32_t  restore_ext_high;
    int32_t  restore_sign[3];
    uint32_t restore_endpoint_mask;
    uint32_t reserved[4];
} GantryMailbox;

extern volatile GantryMailbox g_gantry;
void gantry_mailbox_publish(const GantryCore *gc, uint32_t now_us);
void gantry_mailbox_init(void);

/* TASK-035 gantry_position：扩展邮箱/板端日志（独立符号，原字段与偏移保持不变；带版本/长度校验） */
#define GC_EXT_MAGIC 0x47545832u /* "GTX2" */
#define GC_EXT_VERSION 2u
#define GC_EXT_CAP_POSITION 0x1u
#define GC_EXT_CAP_LOG 0x2u
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t length;          /* 本结构字节数，供主机校验 */
    uint32_t caps;
    uint32_t move_result;     /* GC_MOVE_RES_* */
    uint32_t move_reject;     /* GC_MOVE_REJ_* */
    uint32_t move_done_mask;
    uint32_t move_group;
    uint32_t move_elapsed_ms;
    int32_t  move_target[3];
    int32_t  lift_diff_base;
    int32_t  lift_diff_now;
    int32_t  axis_ilim[3];
    int32_t  rpm_param;
    int32_t  current_param;
    int32_t  sync_limit;
    uint32_t log_capacity;
    uint32_t log_record_size;
    uint32_t move_reject_seq;
    uint32_t need_fresh_cmd;
    uint32_t hold_mask;
    uint32_t move_mask;
    /* v2: 请求/执行/动态参考分离与三轴参数回读 */
    int32_t  move_req_target[3];
    int32_t  move_ref[3];
    int32_t  lift_sync_err;
    int32_t  lift_arm_diff;
    uint32_t move_timeout_ms;
    int32_t  lift_progress_m;   /* progress*1000 */
    int32_t  pos_kp_m[3], pos_kd_m[3];
    int32_t  vel_kff_m[3], vel_kp_m[3], vel_ki_m[3];
    int32_t  hold_kp_m[3], hold_ki_m[3], hold_kv_m[3];
    int32_t  ff_up[3], ff_down[3], hold_ff[3];
} GantryExtMailbox;

#define GC_LOG_MAGIC 0x474C4F47u /* "GLOG" */
#define GC_LOG_VERSION 1u
#define GC_LOG_CAPACITY 1024u
#define GC_LOG_RECORD_WORDS 42u
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t record_size;     /* sizeof(GantryLogRecord) */
    uint32_t capacity;
    volatile uint32_t head;   /* 下一写入下标 */
    volatile uint32_t count;  /* 有效记录数(<=capacity) */
    uint32_t total;           /* 累计写入总数 */
    uint32_t tick_us;         /* 采样周期 */
} GantryLogHeader;

typedef struct {
    uint32_t time_ms;
    uint32_t flags;           /* [7:0]state [15:8]fault [23:16]move_result [31:24]move_reject */
    uint32_t tx_frames, tx_done, tx_fail;
    int32_t  pos[3];
    int32_t  target[3];
    int32_t  vref[3];
    int32_t  vphys[3];
    int32_t  kff[3];
    int32_t  pi[3];
    int32_t  sync[3];
    int32_t  u_before[3];
    int32_t  u_after[3];
    int32_t  fb_cur[3];
    int32_t  fb_rpm[3];
    uint32_t aux[3];          /* bit0..23 age_ms, bit24..31 temp_c */
    int32_t  lift_diff;       /* (左-右)相对初始基准的偏差 counts */
} GantryLogRecord;

#if defined(GC_POSITION_POLICY)
extern volatile GantryExtMailbox g_gantry_ext;
extern volatile GantryLogHeader g_gantry_log_hdr;
extern volatile GantryLogRecord g_gantry_log[GC_LOG_CAPACITY];
#endif
#endif
