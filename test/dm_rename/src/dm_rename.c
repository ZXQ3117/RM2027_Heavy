/* TASK-021 MC02 达妙 ESC_ID 改号固件（CAN3/FDCAN3, Master0, 单独工具入口）
 * 只通过 DAP/SWD 邮箱 g_dm_rename 接收命令；正常控制固件不包含本模块。
 * 只修改 ESC_ID(RID8)，保存 0xAA/0x01；不发送使能/失能/零位/运动帧。
 * 写/保存帧仅在 MC02_CAN_ID_TOOL 构建中由协议层放行；只读构建拒绝写命令。 */
#include "dm_rename.h"
#include "Board/Mc02CanBus.h"
#include <string.h>

#define DM_READ_OP 0x33u
#define DM_WRITE_OP 0x55u
#define DM_SAVE_OP 0xAAu
#define DM_ESC 8u
#define DM_MASTER 7u
#define DM_MODE 10u
#define DM_VERSION 14u
#define DM_P 21u
#define DM_V 22u
#define DM_T 23u
#define DM_TIMEOUT_RID 9u
#define DM_CANBR 35u
#define DM_READ_TIMEOUT_US 22000u
#define DM_WRITE_TIMEOUT_US 22000u
#define DM_SAVE_TIMEOUT_US 70000u

volatile DmRenameMailbox g_dm_rename;
static uint32_t last_seq;
static Mc02CanTxRequest req;

static uint32_t u32_from_le(const uint8_t *d)
{
    return (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) |
           ((uint32_t)d[3] << 24);
}
static void delay_us(uint32_t us)
{
    const uint64_t t0 = Mc02Can_TimeUs64();
    while (Mc02Can_TimeUs64() - t0 < us) {
        Mc02Can_Poll();
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {}
    }
}
static bool send_and_wait_tx(uint8_t bus, uint16_t id, uint8_t dlc,
                             const uint8_t *data, uint64_t *submit_us)
{
    if (Mc02Can_SendRequest(bus, id, dlc, data, &req) != HAL_OK) {
        g_dm_rename.tx_fail++;
        return false;
    }
    g_dm_rename.tx_frames++;
    const uint64_t t0 = Mc02Can_TimeUs64();
    while (req.Pending) {
        Mc02Can_TxPoll();
        if (Mc02Can_TimeUs64() - t0 > 10000u) {
            Mc02Can_Abort(&req);
            break;
        }
    }
    if (req.Pending || !(req.Flags & FDCAN_TX_EVENT)) {
        g_dm_rename.tx_fail++;
        return false;
    }
    g_dm_rename.tx_done++;
    *submit_us = req.SubmitUs;
    return true;
}

/* 读寄存器：校验总线/ID/DLC/设备号/0x33/寄存器号/新鲜时标；错配不推进 */
static bool read_reg(uint8_t dev, uint8_t rid, uint32_t *value)
{
    uint8_t p[4];
    if (!Mc02Can_EncodeDamiaoRead(dev, rid, p)) return false;
    uint64_t submit_us = 0;
    if (!send_and_wait_tx(MC02_CAN_BUS3, MC02_CAN3_REGISTER_ID, 4u, p, &submit_us))
        return false;
    const uint64_t deadline = Mc02Can_TimeUs64() + DM_READ_TIMEOUT_US;
    while (Mc02Can_TimeUs64() < deadline) {
        Mc02Can_Poll();
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            if (f.bus != MC02_CAN_BUS3 || f.id != MC02_CAN3_MASTER_ID || f.dlc != 8u)
                continue;
            const uint8_t *d = f.data;
            if (d[1] == 0u && d[2] == DM_READ_OP) {
                if (d[0] == dev && d[3] == rid && f.rx_us >= submit_us) {
                    g_dm_rename.rx_replies++;
                    g_dm_rename.last_reply_dev = dev;
                    g_dm_rename.last_reply_rid = rid;
                    g_dm_rename.last_reply_value = u32_from_le(d + 4);
                    if (value) *value = g_dm_rename.last_reply_value;
                    return true;
                }
                g_dm_rename.rx_mismatch++;
            } else if ((d[0] & 15u) == dev) {
                /* 被动状态帧与读参分离，不计入匹配 */
            }
        }
    }
    g_dm_rename.timeouts++;
    return false;
}

static bool read_float(uint8_t dev, uint8_t rid, float *v)
{
    uint32_t raw;
    if (!read_reg(dev, rid, &raw)) return false;
    memcpy(v, &raw, 4);
    return true;
}

static void identify(uint8_t dev, DmDevInfo *info)
{
    memset(info, 0, sizeof *info);
    uint32_t ver = 0, esc = 0, master = 0, mode = 0, r9 = 0, r35 = 0;
    if (!read_reg(dev, DM_VERSION, &ver)) return;
    info->present = 1u;
    info->version = ver;
    const bool ok_esc = read_reg(dev, DM_ESC, &esc);
    const bool ok_master = read_reg(dev, DM_MASTER, &master);
    const bool ok_mode = read_reg(dev, DM_MODE, &mode);
    const bool ok_p = read_float(dev, DM_P, &info->pmax);
    const bool ok_v = read_float(dev, DM_V, &info->vmax);
    const bool ok_t = read_float(dev, DM_T, &info->tmax);
    info->esc_id = esc;
    info->master = master;
    info->mode = mode;
    if (read_reg(dev, DM_TIMEOUT_RID, &r9)) info->rid9_timeout = r9;
    if (read_reg(dev, DM_CANBR, &r35)) info->rid35_canbr = r35;
    info->valid = (ok_esc && esc == dev ? 1u : 0u) |
                  (ok_master && ok_mode && master == 0u && mode == 1u ? 2u : 0u) |
                  (ok_p && ok_v && ok_t ? 4u : 0u);
}

static bool model_ok(const DmDevInfo *d, bool dm4340)
{
    if (dm4340)
        return d->vmax > 9.9f && d->vmax < 10.1f && d->tmax > 27.9f && d->tmax < 28.1f;
    return d->vmax > 29.9f && d->vmax < 30.1f && d->tmax > 9.9f && d->tmax < 10.1f;
}

static void do_scan(void)
{
    memset((void *)g_dm_rename.dev, 0, sizeof g_dm_rename.dev);
    g_dm_rename.present_count = 0u;
    for (uint8_t dev = 1u; dev <= 8u; ++dev) {
        DmDevInfo info;
        identify(dev, &info);
        memcpy((void *)&g_dm_rename.dev[dev], &info, sizeof info);
        if (g_dm_rename.dev[dev].present) g_dm_rename.present_count++;
    }
    g_dm_rename.result = DMR_RES_SCANNED;
}

#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
static bool wait_ctrl_reply(uint8_t kind, uint8_t old_id, uint8_t new_id,
                            uint64_t submit_us, uint32_t timeout_us)
{
    const uint64_t deadline = Mc02Can_TimeUs64() + timeout_us;
    while (Mc02Can_TimeUs64() < deadline) {
        Mc02Can_Poll();
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            if (f.bus != MC02_CAN_BUS3 || f.id != MC02_CAN3_MASTER_ID || f.rx_us < submit_us)
                continue;
            const uint8_t *d = f.data;
            const uint8_t target = (kind == DM_WRITE_OP) ? new_id : old_id;
            const uint32_t le_new = (uint32_t)new_id;
            if (kind == DM_WRITE_OP) {
                if (f.dlc == 8u && d[1] == 0u && d[2] == DM_WRITE_OP && d[3] == DM_ESC &&
                    (d[0] == old_id || d[0] == new_id) && u32_from_le(d + 4) == le_new) {
                    g_dm_rename.rx_replies++;
                    return true;
                }
            } else {
                if ((f.dlc == 4u || f.dlc == 8u) && d[0] == target && d[1] == 0u &&
                    d[2] == DM_SAVE_OP && d[3] == 0x01u) {
                    g_dm_rename.rx_replies++;
                    return true;
                }
            }
            g_dm_rename.rx_mismatch++;
        }
    }
    g_dm_rename.timeouts++;
    return false;
}

static void do_write_esc(uint8_t old_id, uint8_t new_id)
{
    /* 仅允许 TASK-021 授权迁移表：右履带6→1、左履带5→2、右关节8→3、左关节7→4 */
    bool ok_pair = false, dm4340 = false;
    if (old_id == 6u && new_id == 1u) ok_pair = true;
    else if (old_id == 5u && new_id == 2u) ok_pair = true;
    else if (old_id == 8u && new_id == 3u) { ok_pair = true; dm4340 = true; }
    else if (old_id == 7u && new_id == 4u) { ok_pair = true; dm4340 = true; }
    if (!ok_pair) { g_dm_rename.result = DMR_RES_INVALID; return; }

    DmDevInfo old_info, new_info, old_check;
    identify(old_id, &old_info);
    identify(new_id, &new_info);
    g_dm_rename.last_old_present = old_info.present;
    g_dm_rename.last_new_present = new_info.present;
    if (old_info.present && new_info.present) { g_dm_rename.result = DMR_RES_AMBIGUOUS; return; }
    /* 已改好且只在新地址正确响应：只核验，不重复写入 Flash */
    if (!old_info.present && new_info.present) {
        if (new_info.valid == 7u && new_info.esc_id == new_id &&
            new_info.master == 0u && new_info.mode == 1u && model_ok(&new_info, dm4340)) {
            g_dm_rename.result = DMR_RES_MATCHED;
        } else {
            g_dm_rename.result = DMR_RES_CHECK_FAILED;
        }
        return;
    }
    if (!old_info.present || old_info.valid != 7u || old_info.esc_id != old_id ||
        old_info.master != 0u || old_info.mode != 1u || !model_ok(&old_info, dm4340)) {
        g_dm_rename.result = DMR_RES_CHECK_FAILED;
        return;
    }
    /* 写 ESC_ID：0x7FF DLC8 [old,0,0x55,8, new_le4]，只发一次，不自动重试 */
    uint8_t w[8] = {old_id, 0u, DM_WRITE_OP, DM_ESC,
                    new_id, 0u, 0u, 0u};
    uint64_t submit_us = 0;
    g_dm_rename.ack_write = 0u;
    if (send_and_wait_tx(MC02_CAN_BUS3, MC02_CAN3_REGISTER_ID, 8u, w, &submit_us) &&
        wait_ctrl_reply(DM_WRITE_OP, old_id, new_id, submit_us, DM_WRITE_TIMEOUT_US))
        g_dm_rename.ack_write = 1u;
    delay_us(10000u);
    /* 写入后设备可能立即使用新地址：多项回读一致才保存 */
    identify(new_id, &new_info);
    g_dm_rename.last_new_present = new_info.present;
    if (!new_info.present || new_info.valid != 7u || new_info.esc_id != new_id ||
        new_info.master != 0u || new_info.mode != 1u || !model_ok(&new_info, dm4340)) {
        g_dm_rename.result = g_dm_rename.ack_write ? DMR_RES_CHECK_FAILED : DMR_RES_WRITE_FAILED;
        return;
    }
    g_dm_rename.result = DMR_RES_TEMPORARY;
    identify(old_id, &old_check);
    g_dm_rename.last_old_present = old_check.present;
    if (old_check.present) { g_dm_rename.result = DMR_RES_CHECK_FAILED; return; }
    /* 保存 0xAA DLC4 [new,0,0xAA,1] */
    uint8_t s[4] = {new_id, 0u, DM_SAVE_OP, 0x01u};
    submit_us = 0;
    g_dm_rename.ack_save = 0u;
    if (send_and_wait_tx(MC02_CAN_BUS3, MC02_CAN3_REGISTER_ID, 4u, s, &submit_us) &&
        wait_ctrl_reply(DM_SAVE_OP, new_id, new_id, submit_us, DM_SAVE_TIMEOUT_US))
        g_dm_rename.ack_save = 1u;
    delay_us(60000u);
    identify(new_id, &new_info);
    identify(old_id, &old_check);
    g_dm_rename.last_new_present = new_info.present;
    g_dm_rename.last_old_present = old_check.present;
    if (new_info.present && new_info.valid == 7u && new_info.esc_id == new_id &&
        new_info.master == 0u && new_info.mode == 1u && model_ok(&new_info, dm4340) &&
        !old_check.present) {
        g_dm_rename.result = g_dm_rename.ack_save ? DMR_RES_CHANGED : DMR_RES_STORE_UNCONFIRMED;
    } else {
        g_dm_rename.result = DMR_RES_VERIFY_FAILED;
    }
}
#endif

HAL_StatusTypeDef DmRename_Init(FDCAN_HandleTypeDef *c1, FDCAN_HandleTypeDef *c2,
                                FDCAN_HandleTypeDef *c3)
{
    memset((void *)&g_dm_rename, 0, sizeof g_dm_rename);
    const HAL_StatusTypeDef st = Mc02Can_Init(c1, c2, c3);
    if (st != HAL_OK) return st;
    g_dm_rename.magic = DM_RENAME_MAGIC;
#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
    g_dm_rename.write_enabled = 1u;
#else
    g_dm_rename.write_enabled = 0u;
#endif
    g_dm_rename.status = 0u;
    last_seq = 0u;
    return HAL_OK;
}

void DmRename_Poll(void)
{
    Mc02Can_Poll();
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) {} /* 空闲时丢弃被动帧，命令内自行读取 */
    volatile DmRenameMailbox *m = &g_dm_rename;
    if (m->magic != DM_RENAME_MAGIC || m->seq == last_seq || m->cmd == DMR_CMD_NONE)
        return;
    last_seq = m->seq;
    m->status = 1u;
    m->result = DMR_RES_OK;
    m->rx_replies = m->rx_mismatch = m->timeouts = 0u;
    m->tx_frames = m->tx_done = m->tx_fail = 0u;
    if (m->cmd == DMR_CMD_SCAN) {
        do_scan();
        m->status = 2u;
    } else if (m->cmd == DMR_CMD_READ) {
        uint32_t v = 0;
        if (read_reg((uint8_t)m->arg_dev, (uint8_t)m->arg_rid, &v)) {
            m->result = DMR_RES_READ_OK;
            m->status = 2u;
        } else {
            m->result = DMR_RES_CHECK_FAILED;
            m->status = 3u;
        }
    } else if (m->cmd == DMR_CMD_WRITE_ESC) {
#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
        do_write_esc((uint8_t)m->arg_dev, (uint8_t)m->arg_value);
        m->status = 2u;
#else
        m->result = DMR_RES_INVALID;
        m->status = 3u;
#endif
    } else {
        m->result = DMR_RES_INVALID;
        m->status = 3u;
    }
    m->cmd = DMR_CMD_NONE;
}
