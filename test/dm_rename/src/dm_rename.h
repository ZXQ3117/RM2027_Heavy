#ifndef DM_RENAME_H
#define DM_RENAME_H
#include "fdcan.h"
#include <stdbool.h>
#include <stdint.h>
#define DM_RENAME_MAGIC 0x444d524eu /* "DMRN" */
typedef enum {
    DMR_CMD_NONE = 0, DMR_CMD_SCAN = 1, DMR_CMD_READ = 2, DMR_CMD_WRITE_ESC = 3
} DmRenameCmd;
typedef enum {
    DMR_RES_OK = 0, DMR_RES_SCANNED = 1, DMR_RES_CHANGED = 2, DMR_RES_MATCHED = 3,
    DMR_RES_INVALID = 4, DMR_RES_AMBIGUOUS = 5, DMR_RES_CHECK_FAILED = 6,
    DMR_RES_WRITE_FAILED = 7, DMR_RES_TEMPORARY = 8, DMR_RES_STORE_UNCONFIRMED = 9,
    DMR_RES_VERIFY_FAILED = 10, DMR_RES_READ_OK = 11
} DmRenameResult;
typedef struct {
    uint32_t present;
    uint32_t esc_id, master, mode, version;
    float pmax, vmax, tmax;
    uint32_t rid9_timeout, rid35_canbr;
    uint32_t valid;
} DmDevInfo;
typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t cmd;
    uint32_t arg_dev;
    uint32_t arg_rid;
    uint32_t arg_value;
    uint32_t status;      /* 0 idle, 1 busy, 2 done, 3 rejected */
    uint32_t result;      /* DmRenameResult */
    uint32_t write_enabled;
    uint32_t tx_frames, tx_done, tx_fail, rx_replies, rx_mismatch, timeouts;
    uint32_t last_reply_dev, last_reply_rid, last_reply_value;
    uint32_t last_old_present, last_new_present, present_count;
    uint32_t ack_write, ack_save;
    DmDevInfo dev[16];    /* index 1..8 */
} DmRenameMailbox;
extern volatile DmRenameMailbox g_dm_rename;
HAL_StatusTypeDef DmRename_Init(FDCAN_HandleTypeDef *c1, FDCAN_HandleTypeDef *c2,
                                FDCAN_HandleTypeDef *c3);
void DmRename_Poll(void);
#endif
