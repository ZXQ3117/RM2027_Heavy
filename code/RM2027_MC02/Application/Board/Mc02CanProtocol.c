#include "Board/Mc02CanProtocol.h"
#if defined(MC02_DUAL_BOARD) && (!defined(MC02_BOARD_ROLE) || ((MC02_BOARD_ROLE != 1) && (MC02_BOARD_ROLE != 2)))
#error "MC02_DUAL_BOARD requires MC02_BOARD_ROLE=1 or 2"
#endif
#include <math.h>
#include <string.h>

#define BIT(n) (1u << (n))

/* TASK-034 板2 CAN2上装模式确认状态；上电默认UNKNOWN，未确认模式禁止输出。 */
static Mc02Can2PitchMode g_can2_pitch_mode = MC02_CAN2_PITCH_MODE_UNKNOWN;

void Mc02Can_SetCan2PitchMode(Mc02Can2PitchMode mode)
{
    g_can2_pitch_mode = mode;
}

Mc02Can2PitchMode Mc02Can_GetCan2PitchMode(void)
{
    return g_can2_pitch_mode;
}

bool Mc02Can_DamiaoRange(uint8_t dev, float *pmax, float *vmax, float *tmax)
{
    if (dev < MC02_CAN3_DEV_FIRST || dev > MC02_CAN3_DEV_LAST) return false;
    const float p = MC02_DM_PMAX_RAD;
    float v, t;
    if (dev == MC02_CAN3_ID_JOINT_RIGHT || dev == MC02_CAN3_ID_JOINT_LEFT) {
        v = MC02_DM4340_VMAX_RADPS;       /* DM4340 后腿关节 3/4 */
        t = MC02_DM4340_TMAX_NM;
    } else {
        v = MC02_DM4310_VMAX_RADPS;       /* DM4310: 履带 1/2、拨弹预留 5 */
        t = MC02_DM4310_TMAX_NM;
    }
    if (pmax) *pmax = p;
    if (vmax) *vmax = v;
    if (tmax) *tmax = t;
    return true;
}

bool Mc02Can_RidAllowedRead(uint8_t rid)
{
    /* C 板 lns_config.h LNS_REG_RIDS + LNS_DETAIL_RIDS */
    static const uint8_t allowed[] = {
        8u, 7u, 10u, 14u, 21u, 22u, 23u, 9u,
        1u, 3u, 13u, 16u, 17u, 18u, 19u, 20u, 24u, 30u, 60u, 80u, 81u
    };
    for (unsigned i = 0; i < sizeof allowed; ++i)
        if (allowed[i] == rid) return true;
    return false;
}

static bool is_c620_fb_id(uint16_t id)
{
    return id >= 0x201u && id <= 0x208u;
}

#ifdef MC02_DUAL_BOARD
/* TASK-029 CAN3 板间链路标准帧：板1->板2 0x310，板2->板1 0x311 */
#define MC02_LINK_ID_B1_B2 0x310u
#define MC02_LINK_ID_B2_B1 0x311u
static bool is_link_id(uint16_t id)
{
    return id == MC02_LINK_ID_B1_B2 || id == MC02_LINK_ID_B2_B1;
}
#endif

static Mc02CanVerdict check_damiao_rx(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    (void)id;
    if (id != MC02_CAN3_MASTER_ID) return MC02_CAN_REJECT_ID;
    if (!data) return MC02_CAN_REJECT_PAYLOAD;
#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
    if (dlc == 4u) {
        if (data[1] == 0u && data[2] == MC02_CAN3_SAVE_MAGIC && data[3] == 0x01u) {
            const uint8_t d4 = data[0];
            if (d4 >= 1u && d4 <= 8u && (BIT(d4) & MC02_CAN3_TOOL_DEV_MASK))
                return MC02_CAN_OK;
        }
        return MC02_CAN_REJECT_PAYLOAD;
    }
#endif
    if (dlc != 8u) return MC02_CAN_REJECT_DLC;
    const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
    if (dev < MC02_CAN3_DEV_FIRST || dev > 8u || !(BIT(dev) & MC02_CAN3_TOOL_DEV_MASK))
        return MC02_CAN_REJECT_PAYLOAD;
    return MC02_CAN_OK;
}

static Mc02CanVerdict check_damiao_tx(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    if (id == MC02_CAN3_REGISTER_ID) {
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        const uint8_t dev = data[0];
#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
        if (data[2] == MC02_CAN3_CTRL_MAGIC && data[3] == 8u) {
            if (dlc != 8u) return MC02_CAN_REJECT_DLC;
            if (data[1] != 0x00u || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
                !(BIT(dev) & MC02_CAN3_TOOL_DEV_MASK)) return MC02_CAN_REJECT_PAYLOAD;
            const uint32_t new_id = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                    ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            if (new_id < 1u || new_id > 15u) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
        if (data[2] == MC02_CAN3_SAVE_MAGIC && data[3] == 0x01u) {
            if (dlc != 4u) return MC02_CAN_REJECT_DLC;
            if (data[1] != 0x00u || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
                !(BIT(dev) & MC02_CAN3_TOOL_DEV_MASK)) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
#endif
        if (data[2] == 0xCCu) {
            if (dlc != 8u) return MC02_CAN_REJECT_DLC;
            if (data[1] != 0x00u || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
                !(BIT(dev) & MC02_CAN3_READ_DEV_MASK)) return MC02_CAN_REJECT_PAYLOAD;
            for (unsigned i = 3u; i < 8u; ++i)
                if (data[i] != 0u) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
        if (dlc != 4u) return MC02_CAN_REJECT_DLC;
        if (dev < MC02_CAN3_DEV_FIRST || dev > 8u || !(BIT(dev) & MC02_CAN3_READ_DEV_MASK))
            return MC02_CAN_REJECT_PAYLOAD;
        if (data[1] != 0x00u || data[2] != MC02_CAN3_READ_MAGIC || !Mc02Can_RidAllowedRead(data[3]))
            return MC02_CAN_REJECT_PAYLOAD;
        return MC02_CAN_OK;
    }
    if (id >= MC02_CAN3_DEV_FIRST && id <= MC02_CAN3_DEV_LAST) {
        if (!(BIT(id) & MC02_CAN3_MOTION_DEV_MASK)) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    return MC02_CAN_REJECT_ID;
}

#if defined(MC02_DIAL_TEST)
/* TASK-030 单板拨盘专项：仅 CAN2；只读构建仅允许 ID5 只读查询/回复与 CAN2上装被动反馈；
 * 点动构建才允许对 CAN2 设备号5发送 MIT/使能/失能帧。其它总线/帧全部拒绝。 */
static bool dial_upper_fb_id(uint16_t id)
{
    return id == 0x201u || id == 0x202u || id == 0x203u || id == 0x205u || id == 0x208u;
}
#endif

#if defined(MC02_BOARD1_DIAG)
/* TASK-030第7节 板1单板九轴只读联检：
 * CAN1 只收四麦轮0x201-0x204（禁止任何发送）；CAN2 只处理达妙ID1..5只读查询/应答；
 * CAN3 停发/不收；所有MIT/使能/失能/改号/写参帧拒绝。 */
static bool diag_damiao_tx_readonly(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    if (id != MC02_CAN3_REGISTER_ID || !data) return false;
    const uint8_t dev = data[0];
    if (dev < 1u || dev > 5u || data[1] != 0u) return false;
    if (data[2] == MC02_CAN3_READ_MAGIC) {
        if (dlc != 4u) return false;
        return Mc02Can_RidAllowedRead(data[3]);
    }
    if (data[2] == 0xCCu) {
        if (dlc != 8u) return false;
        for (unsigned i = 3u; i < 8u; ++i) if (data[i] != 0u) return false;
        return true;
    }
    return false;
}
#endif

Mc02CanVerdict Mc02Can_CheckRx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data, bool classic_std)
{
    if (!classic_std) return MC02_CAN_REJECT_FRAME_TYPE;
#if defined(MC02_BOARD1_SINGLE)
    /* 板1单板新映射：CAN1四麦轮收发；CAN2达妙1-5只读+1-4运动；CAN3停用 */
    if (bus == MC02_CAN_BUS1) {
        if (id < 0x201u || id > 0x204u) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (id != MC02_CAN3_MASTER_ID) return MC02_CAN_REJECT_ID;
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        if (dlc != 8u) return MC02_CAN_REJECT_DLC;
        const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
#if defined(MC02_BOARD1_LEGS_ONLY)
        if (dev < 3u || dev > 4u) return MC02_CAN_REJECT_PAYLOAD;
#else
        if (dev < 1u || dev > 5u) return MC02_CAN_REJECT_PAYLOAD;
#endif
        return MC02_CAN_OK;
    }
#if defined(MC02_SINGLE_DAP_APP)
    /* 单DAP槽应用：CAN3接收板2桥转发的IAP请求（AUTO_ENTER） */
    if (bus == MC02_CAN_BUS3) {
        if (id >= 0x321u && id <= 0x324u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
        return MC02_CAN_REJECT_ID;
    }
#endif
    return MC02_CAN_REJECT_ID;
#endif
#if defined(MC02_BOARD1_DIAG)
    if (bus == MC02_CAN_BUS1) {
        if (id < 0x201u || id > 0x204u) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (id != MC02_CAN3_MASTER_ID) return MC02_CAN_REJECT_ID;
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        if (dlc != 8u) return MC02_CAN_REJECT_DLC;
        const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
        if (dev < 1u || dev > 5u) return MC02_CAN_REJECT_PAYLOAD;
        return MC02_CAN_OK;
    }
    return MC02_CAN_REJECT_ID; /* CAN3停收 */
#endif
#if defined(MC02_DIAL_TEST)
    if (bus != MC02_CAN_BUS2) return MC02_CAN_REJECT_ID; /* CAN1/CAN3 不参与拨盘专项 */
    if (dial_upper_fb_id(id)) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    if (id == MC02_CAN3_MASTER_ID) {
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        if (dlc != 8u) return MC02_CAN_REJECT_DLC;
        if ((data[0] & 0x0fu) != 5u) return MC02_CAN_REJECT_PAYLOAD; /* 仅设备号5达妙回复/状态 */
        return MC02_CAN_OK;
    }
    return MC02_CAN_REJECT_ID;
#endif
#ifdef MC02_DUAL_BOARD
#if MC02_BOARD_ROLE == 1
    if (bus == MC02_CAN_BUS1) {
        /* 板1 CAN1 仅四麦轮反馈 0x201..0x204 */
        if (id < 0x201u || id > 0x204u) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) return check_damiao_rx(id, dlc, data);
    if (bus == MC02_CAN_BUS3) {
        if (id == MC02_LINK_ID_B2_B1) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#if defined(MC02_SINGLE_DAP_APP)
        /* TASK-029 单DAP槽应用：接收板2桥转发的CAN3标准IAP请求(0x321..0x324)以支持AUTO_ENTER */
        if (id >= 0x321u && id <= 0x324u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#endif
        return MC02_CAN_REJECT_ID;
    }
#else
    if (bus == MC02_CAN_BUS1) {
        /* 板2 CAN1 仅双摩擦轮反馈：左ID1=0x201、右ID2=0x202（旧5/6 0x205/206拒绝） */
        if (Mc02Can_Can1FrictionSlot(id) < 0) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (Mc02Can_Can2FeedbackSlot(id) < 0) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3) {
        if (id == MC02_LINK_ID_B1_B2) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#if defined(MC02_SINGLE_DAP_BRIDGE)
        /* TASK-029 单DAP桥：接收板1引导/槽应用对IAP请求的CAN3应答(0x331..0x334) */
        if (id >= 0x331u && id <= 0x334u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#endif
        return MC02_CAN_REJECT_ID;
    }
#endif
    return MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        if (id < MC02_CAN1_FB_FIRST_ID || id > MC02_CAN1_FB_LAST_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        /* 允许反馈集合离散：0x201/202/203 龙门架、0x205 自锁、0x208 Pitch */
        if (Mc02Can_Can2FeedbackSlot(id) < 0) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3) {
#if defined(MC02_GANTRY_IAP_BRIDGE)
        /* TASK-029：gantry_cal板2内嵌单DAP桥，接收板1引导/槽应用ACK帧 */
        if (id >= 0x331u && id <= 0x334u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#endif
        return check_damiao_rx(id, dlc, data);
    }
#endif
    return MC02_CAN_REJECT_ID;
}

Mc02CanVerdict Mc02Can_CheckTx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data)
{
#if defined(MC02_DUAL_BOARD) && defined(MC02_LINK_ONLY)
    /* TASK-034 首次联检：发送入口只放行CAN3状态帧，CAN1/CAN2含零指令/读参/使能全部拒绝。 */
    if (bus != MC02_CAN_BUS3) return MC02_CAN_REJECT_ID;
#endif
#if defined(MC02_BOARD1_SINGLE)
    if (bus == MC02_CAN_BUS1) {
        if (id != MC02_CAN1_GROUP_1_4_ID) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (id == MC02_CAN3_REGISTER_ID) {
            if (!data) return MC02_CAN_REJECT_PAYLOAD;
#if defined(MC02_BOARD1_LEGS_ONLY)
            if (data[1] != 0u || data[0] < 3u || data[0] > 4u) return MC02_CAN_REJECT_PAYLOAD;
#else
            if (data[1] != 0u || data[0] < 1u || data[0] > 5u) return MC02_CAN_REJECT_PAYLOAD;
#endif
            if (data[2] == MC02_CAN3_READ_MAGIC) {
                if (dlc != 4u) return MC02_CAN_REJECT_DLC;
                return Mc02Can_RidAllowedRead(data[3]) ? MC02_CAN_OK : MC02_CAN_REJECT_PAYLOAD;
            }
            if (data[2] == 0xCCu) {
                if (dlc != 8u) return MC02_CAN_REJECT_DLC;
                for (unsigned i=3u;i<8u;++i) if (data[i]!=0u) return MC02_CAN_REJECT_PAYLOAD;
                return MC02_CAN_OK;
            }
            return MC02_CAN_REJECT_PAYLOAD;
        }
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
#if defined(MC02_BOARD1_LEGS_ONLY)
        if (id == 3u || id == 4u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC; /* 专项仅腿3/4 */
#else
        if (id >= 1u && id <= 4u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC; /* 履带1/2+腿3/4 */
#endif
        return MC02_CAN_REJECT_ID;
    }
    return MC02_CAN_REJECT_ID;
#endif
#if defined(MC02_BOARD1_DIAG)
    if (bus != MC02_CAN_BUS2) return MC02_CAN_REJECT_ID; /* CAN1禁发、CAN3停发 */
    return diag_damiao_tx_readonly(id, dlc, data) ? MC02_CAN_OK : MC02_CAN_REJECT_PAYLOAD;
#endif
#if defined(MC02_DIAL_TEST)
    if (bus != MC02_CAN_BUS2) return MC02_CAN_REJECT_ID;
    if (id == MC02_CAN3_REGISTER_ID) {
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        if (data[0] != 5u || data[1] != 0u) return MC02_CAN_REJECT_PAYLOAD;
        if (data[2] == MC02_CAN3_READ_MAGIC) {
            if (dlc != 4u) return MC02_CAN_REJECT_DLC;
            return Mc02Can_RidAllowedRead(data[3]) ? MC02_CAN_OK : MC02_CAN_REJECT_PAYLOAD;
        }
        if (data[2] == 0xCCu) {
            if (dlc != 8u) return MC02_CAN_REJECT_DLC;
            for (unsigned i = 3u; i < 8u; ++i) if (data[i] != 0u) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
        return MC02_CAN_REJECT_PAYLOAD;
    }
#if defined(MC02_DIAL_JOG)
    if (id == 5u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC; /* 仅ID5 MIT/使能/失能 */
#endif
    return MC02_CAN_REJECT_ID;
#endif
#ifdef MC02_DUAL_BOARD
#if MC02_BOARD_ROLE == 1
    if (bus == MC02_CAN_BUS1) {
        if (id != MC02_CAN1_GROUP_1_4_ID) return MC02_CAN_REJECT_ID; /* 板1仅四轮 0x200 */
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) return check_damiao_tx(id, dlc, data);
    if (bus == MC02_CAN_BUS3)
        return (id == MC02_LINK_ID_B1_B2) ? (dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC) : MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        /* 板2仅摩擦轮 0x200（槽1左ID1/槽2右ID2，槽3/4零）；旧0x1FF拒绝 */
        if (id != MC02_CAN1_GROUP_1_4_ID) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        /* TASK-034 板2 CAN2上装：0x200槽4必须零；0x1FF/0x1FE按已确认Pitch模式校验未分配槽为零。 */
        if (id != MC02_CAN2_GROUP_1_4_ID && id != MC02_CAN2_GROUP_5_8_ID &&
            id != MC02_CAN2_GROUP_PITCH_CURRENT_ID)
            return MC02_CAN_REJECT_ID;
        if (dlc != 8u) return MC02_CAN_REJECT_DLC;
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        if (id == MC02_CAN2_GROUP_1_4_ID) {
            /* 槽4空置：字节6/7必须为零 */
            if (data[6] != 0u || data[7] != 0u) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
        if (g_can2_pitch_mode == MC02_CAN2_PITCH_MODE_VOLTAGE) {
            if (id == MC02_CAN2_GROUP_5_8_ID) {
                /* 电压模式 0x1FF=[Pitch,自锁,0,0]：槽3/4字节4..7为零 */
                if (data[4] != 0u || data[5] != 0u || data[6] != 0u || data[7] != 0u)
                    return MC02_CAN_REJECT_PAYLOAD;
                return MC02_CAN_OK;
            }
            return MC02_CAN_REJECT_PAYLOAD; /* 电压模式不使用0x1FE */
        }
        if (g_can2_pitch_mode == MC02_CAN2_PITCH_MODE_CURRENT) {
            if (id == MC02_CAN2_GROUP_PITCH_CURRENT_ID) {
                /* 电流模式 0x1FE=[Pitch,0,0,0]：槽2..4字节2..7为零 */
                for (unsigned i = 2u; i < 8u; ++i) if (data[i] != 0u) return MC02_CAN_REJECT_PAYLOAD;
                return MC02_CAN_OK;
            }
            if (id == MC02_CAN2_GROUP_5_8_ID) {
                /* 电流模式 0x1FF=[0,自锁,0,0]：槽1/3/4字节0,1,4..7为零 */
                if (data[0] != 0u || data[1] != 0u || data[4] != 0u || data[5] != 0u ||
                    data[6] != 0u || data[7] != 0u)
                    return MC02_CAN_REJECT_PAYLOAD;
                return MC02_CAN_OK;
            }
            return MC02_CAN_REJECT_PAYLOAD;
        }
        return MC02_CAN_REJECT_PAYLOAD; /* 模式未确认禁止输出 */
    }
    if (bus == MC02_CAN_BUS3) {
        if (id == MC02_LINK_ID_B2_B1) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#if defined(MC02_SINGLE_DAP_BRIDGE)
        /* TASK-029 单DAP桥：发送IAP请求到板1(0x321..0x324) */
        if (id >= 0x321u && id <= 0x324u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#endif
        return MC02_CAN_REJECT_ID;
    }
#endif
    return MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        if (id != MC02_CAN1_GROUP_1_4_ID && id != MC02_CAN1_GROUP_5_8_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (id != MC02_CAN2_GROUP_1_4_ID && id != MC02_CAN2_GROUP_5_8_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3) {
#if defined(MC02_GANTRY_IAP_BRIDGE)
        /* TASK-029：gantry_cal板2内嵌单DAP桥，发送IAP请求到板1 */
        if (id >= 0x321u && id <= 0x324u) return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
#endif
        return check_damiao_tx(id, dlc, data);
    }
    return MC02_CAN_REJECT_ID;
#endif
}

bool Mc02Can_DecodeC620(uint16_t id, const uint8_t data[8], Mc02C620Feedback *out)
{
    if (!out || !data || !is_c620_fb_id(id)) return false;
    out->angle_raw = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    out->rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    out->current_raw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    out->temp_c = data[6];
    return true;
}

void Mc02Can_EncodeC620Group(const int16_t current[4], uint8_t out[8])
{
    if (!current || !out) return;
    for (unsigned i = 0; i < 4u; ++i) {
        const uint16_t v = (uint16_t)current[i];
        out[i * 2u] = (uint8_t)(v >> 8);
        out[i * 2u + 1u] = (uint8_t)(v & 0xffu);
    }
}

int Mc02Can_Can1FrictionSlot(uint16_t id)
{
    if (id == 0x201u) return 0; /* 左摩擦轮 ID1 */
    if (id == 0x202u) return 1; /* 右摩擦轮 ID2 */
    return -1;
}

void Mc02Can_BuildCan1FrictionFrames(const int16_t friction[2], uint8_t grp200[8])
{
    int16_t f[4] = {0, 0, 0, 0};
    if (friction) { f[0] = friction[0]; f[1] = friction[1]; } /* 槽1左、槽2右，槽3/4零 */
    Mc02Can_EncodeC620Group(f, grp200);
}

void Mc02Can_BuildCan1Frames(const int16_t wheels[4], const int16_t friction[2],
                             uint8_t grp200[8], uint8_t grp1ff[8])
{
    int16_t w[4] = {0, 0, 0, 0};
    int16_t f[4] = {0, 0, 0, 0};
    if (wheels) for (unsigned i = 0; i < 4u; ++i) w[i] = wheels[i];
    if (friction) { f[0] = friction[0]; f[1] = friction[1]; }
    Mc02Can_EncodeC620Group(w, grp200);
    Mc02Can_EncodeC620Group(f, grp1ff);
}

void Mc02Can_BuildCan2Frames(const int16_t gantry[3], int16_t lock_cmd,
                             int16_t pitch_cmd, uint8_t grp200[8], uint8_t grp1ff[8])
{
    int16_t g[4] = {0, 0, 0, 0};
    if (gantry) for (unsigned i = 0; i < 3u; ++i) g[i] = gantry[i];
    Mc02Can_EncodeC620Group(g, grp200);
    int16_t aux[4] = {lock_cmd, 0, 0, pitch_cmd}; /* 历史单板: 0x1FF槽1自锁ID5、槽4 PitchID4 */
    Mc02Can_EncodeC620Group(aux, grp1ff);
}

bool Mc02Can_BuildCan2UpperFrames(const int16_t gantry[3], int16_t lock_cmd,
                                  int16_t pitch_cmd, Mc02Can2PitchMode mode,
                                  uint8_t grp200[8], uint8_t grp1fe[8], uint8_t grp1ff[8])
{
    if (!grp200 || !grp1fe || !grp1ff) return false;
    memset(grp200, 0, 8u); memset(grp1fe, 0, 8u); memset(grp1ff, 0, 8u);
    if (mode != MC02_CAN2_PITCH_MODE_VOLTAGE && mode != MC02_CAN2_PITCH_MODE_CURRENT)
        return false;
    int16_t g[4] = {0, 0, 0, 0};
    if (gantry) for (unsigned i = 0; i < 3u; ++i) g[i] = gantry[i];
    Mc02Can_EncodeC620Group(g, grp200); /* 0x200: 槽1/2/3龙门架，槽4空置零 */
    int16_t cur[4] = {0, 0, 0, 0};
    int16_t aux[4] = {0, 0, 0, 0};
    if (mode == MC02_CAN2_PITCH_MODE_VOLTAGE) {
        aux[0] = pitch_cmd; /* 0x1FF 槽1 Pitch */
        aux[1] = lock_cmd;  /* 0x1FF 槽2 自锁 */
        Mc02Can_EncodeC620Group(aux, grp1ff);
    } else {
        cur[0] = pitch_cmd; /* 0x1FE 槽1 Pitch */
        aux[1] = lock_cmd;  /* 0x1FF 槽2 自锁，槽1保持零 */
        Mc02Can_EncodeC620Group(cur, grp1fe);
        Mc02Can_EncodeC620Group(aux, grp1ff);
    }
    return true;
}

bool Mc02Can_EncodeDamiaoMIT(float position_rad, float velocity_radps, float kp, float kd,
                             float torque_nm, float pmax, float vmax, float tmax,
                             uint8_t out[8])
{
    if (!out || !isfinite(position_rad) || !isfinite(velocity_radps) ||
        !isfinite(kp) || !isfinite(kd) || !isfinite(torque_nm) ||
        !(pmax > 0.0f) || !(vmax > 0.0f) || !(tmax > 0.0f) ||
        kp < 0.0f || kp > 500.0f || kd < 0.0f || kd > 5.0f) return false;
    const float pn = position_rad / pmax;
    const float vn = velocity_radps / vmax;
    const float tn = torque_nm / tmax;
    if (pn < -1.0f || pn > 1.0f || vn < -1.0f || vn > 1.0f || tn < -1.0f || tn > 1.0f)
        return false;
    const unsigned p = (unsigned)((pn + 1.0f) * 0.5f * 65535.0f + 0.5f) & 0xffffu;
    const unsigned v = (unsigned)((vn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    const unsigned kr = (unsigned)(kp / 500.0f * 4095.0f + 0.5f) & 0xfffu;
    const unsigned dr = (unsigned)(kd / 5.0f * 4095.0f + 0.5f) & 0xfffu;
    const unsigned t = (unsigned)((tn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    out[0] = (uint8_t)(p >> 8); out[1] = (uint8_t)p;
    out[2] = (uint8_t)(v >> 4);
    out[3] = (uint8_t)(((v & 0x0fu) << 4) | ((kr >> 8) & 0x0fu));
    out[4] = (uint8_t)kr;
    out[5] = (uint8_t)(dr >> 4);
    out[6] = (uint8_t)(((dr & 0x0fu) << 4) | ((t >> 8) & 0x0fu));
    out[7] = (uint8_t)t;
    return true;
}

bool Mc02Can_EncodeDamiaoMITDevice(uint8_t dev, float position_rad, float velocity_radps,
                                   float kp, float kd, float torque_nm, uint8_t out[8])
{
    if (!(BIT(dev) & MC02_CAN3_MOTION_DEV_MASK)) return false;
    float pmax, vmax, tmax;
    if (!Mc02Can_DamiaoRange(dev, &pmax, &vmax, &tmax)) return false;
    return Mc02Can_EncodeDamiaoMIT(position_rad, velocity_radps, kp, kd, torque_nm,
                                   pmax, vmax, tmax, out);
}

int Mc02Can_Can2FeedbackSlot(uint16_t id)
{
#if defined(MC02_DUAL_BOARD) && MC02_BOARD_ROLE == 2
    /* TASK-034 板2新映射：内部逻辑槽0/1/2龙门架、3自锁、4Pitch；线上反馈地址Pitch=0x205、自锁=0x206。 */
    switch (id) {
    case MC02_CAN2_FB_GANTRY_LEFT_ID:  return 0;
    case MC02_CAN2_FB_GANTRY_RIGHT_ID: return 1;
    case MC02_CAN2_FB_GANTRY_UP_ID:    return 2;
    case MC02_CAN2_FB_LOCK_M2006_ID:   return 3; /* 自锁 M2006/C610 ID6 反馈0x206 -> 逻辑槽3 */
    case MC02_CAN2_FB_PITCH_GM6020_ID: return 4; /* Pitch GM6020 本机ID1 反馈0x205 -> 逻辑槽4 */
    default: return -1; /* 含0x204空位、0x207预留、0x208旧映射 */
    }
#else
    /* 历史单板映射保留：自锁0x205 -> 逻辑槽3，Pitch0x208 -> 逻辑槽4。 */
    switch (id) {
    case MC02_CAN2_FB_GANTRY_LEFT_ID:  return 0;
    case MC02_CAN2_FB_GANTRY_RIGHT_ID: return 1;
    case MC02_CAN2_FB_GANTRY_UP_ID:    return 2;
    case MC02_CAN2_FB_LOCK_ID:         return 3;
    case MC02_CAN2_FB_PITCH_ID:        return 4;
    default: return -1;
    }
#endif
}

bool Mc02Can_EncodeDamiaoRead(uint8_t dev, uint8_t rid, uint8_t out[4])
{
    if (!out || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
        !(BIT(dev) & MC02_CAN3_READ_DEV_MASK) || !Mc02Can_RidAllowedRead(rid))
        return false;
    out[0] = dev; out[1] = 0x00u; out[2] = MC02_CAN3_READ_MAGIC; out[3] = rid;
    return true;
}

static float decode_signed(unsigned raw, unsigned full, float scale)
{
    return ((2.0f * (float)raw - (float)full) / (float)full) * scale;
}

bool Mc02Can_DecodeDamiaoFeedback(const uint8_t data[8], Mc02DamiaoFeedback *out)
{
    if (!data || !out) return false;
    const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
    float pmax, vmax, tmax;
    if (!Mc02Can_DamiaoRange(dev, &pmax, &vmax, &tmax)) return false;
    const unsigned pos = ((unsigned)data[1] << 8) | data[2];
    const unsigned vel = ((unsigned)data[3] << 4) | (data[4] >> 4);
    const unsigned tq = ((unsigned)(data[4] & 0x0fu) << 8) | data[5];
    out->device = dev;
    out->status = (uint8_t)(data[0] >> 4);
    out->mos_temp = data[6];
    out->rotor_temp = data[7];
    out->pos_raw = (uint16_t)pos;
    out->vel_raw = (uint16_t)vel;
    out->torque_raw = (uint16_t)tq;
    out->position_rad = decode_signed(pos, 65535u, pmax);
    out->velocity_radps = decode_signed(vel, 4095u, vmax);
    out->torque_nm = decode_signed(tq, 4095u, tmax);
    return true;
}
