#ifndef MC02_CAN_PROTOCOL_H
#define MC02_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/* TASK-019/020 重装机器人 MC02 三路 CAN 协议与设备路由（不依赖 HAL，可主机测试）
 *
 * 最新接线：
 * TASK-021 最终编号（安装设备优先，预留设备不参与本轮扫描/运动）：
 *  CAN1: 右前1/左前2/左后3/右后4 麦轮 M3508(0x200)；左/右摩擦轮候选 ID5/6(0x1FF)
 *  CAN2: 左1/右2/上3 龙门架 M3508(0x200 前三槽)；Pitch GM6020 ID4(0x1FF 第4槽,
 *        反馈 0x208)；自锁 M2006/C610 ID5(0x1FF 第1槽, 反馈 0x205)；0x200 第4槽置零
 *  CAN3: 右履带1/左履带2 DM4310；右关节3/左关节4 DM4340；
 *        拨弹 DM4310 预留 ID5（本轮只读扫描与运动控制均排除）
 *
 * 跨总线允许重复标准帧号，但每路独立校验；动力帧只允许目标总线/设备。 */

#define MC02_CAN_BUS_COUNT 3u
#define MC02_CAN_BUS1 1u
#define MC02_CAN_BUS2 2u
#define MC02_CAN_BUS3 3u

/* CAN1: 四麦轮 + 双摩擦轮 */
#define MC02_CAN1_WHEEL_COUNT        4u
#define MC02_CAN1_FRICTION_COUNT     2u
#define MC02_CAN1_SLOT_COUNT         6u
#define MC02_CAN1_GROUP_1_4_ID       0x200u
#define MC02_CAN1_GROUP_5_8_ID       0x1FFu
#define MC02_CAN1_FB_FIRST_ID        0x201u
#define MC02_CAN1_FB_LAST_ID         0x206u

/* CAN2: 三龙门架 + M2006自锁 + Pitch
 * 历史单板映射：龙门架槽1-3(0x200 前三槽)，自锁 ID5/槽1(0x1FF 第1槽, 反馈0x205)，
 * Pitch GM6020 ID4/槽4(0x1FF 第4槽, 反馈0x208)。该映射只保留给未定义MC02_DUAL_BOARD的历史单板。
 * TASK-034 双板板2新映射（MC02_DUAL_BOARD && MC02_BOARD_ROLE==2）：
 *   龙门架左/右/上 本机/项目ID1/2/3 -> 反馈0x201/202/203，指令0x200槽1/2/3，槽4空置；
 *   Pitch GM6020 本机ID1/项目编号5 -> 反馈0x205；电压模式0x1FF槽1，电流模式0x1FE槽1；
 *   自锁 M2006/C610 ID6/项目编号6 -> 反馈0x206，电流模式/电压模式均0x1FF槽2；
 *   0x204(空位)、0x207(第二Pitch预留/未启用)、0x208不再作为板2有效反馈。 */
#define MC02_CAN2_SLOT_COUNT         5u
#define MC02_CAN2_GROUP_1_4_ID       0x200u
#define MC02_CAN2_GROUP_5_8_ID       0x1FFu
#define MC02_CAN2_GROUP_PITCH_CURRENT_ID 0x1FEu /* GM6020 电流模式 ID1-4 指令帧 */
#define MC02_CAN2_FB_GANTRY_LEFT_ID  0x201u
#define MC02_CAN2_FB_GANTRY_RIGHT_ID 0x202u
#define MC02_CAN2_FB_GANTRY_UP_ID    0x203u
/* 历史单板离散允许反馈：自锁0x205、Pitch0x208（仅非MC02_DUAL_BOARD构建） */
#define MC02_CAN2_FB_LOCK_ID         0x205u
#define MC02_CAN2_FB_PITCH_ID        0x208u
/* TASK-034 双板板2新反馈地址 */
#define MC02_CAN2_FB_PITCH_GM6020_ID 0x205u
#define MC02_CAN2_FB_LOCK_M2006_ID   0x206u
#define MC02_CAN2_FB_EMPTY_ID        0x204u
#define MC02_CAN2_FB_PITCH2_RESERVED_ID 0x207u

/* CAN3: 达妙最终编号 1-4 实装 + 5 拨弹预留 */
#define MC02_CAN3_DEV_FIRST          1u
#define MC02_CAN3_DEV_LAST           5u
#define MC02_CAN3_DEV_COUNT          5u
#define MC02_CAN3_ID_TRACK_RIGHT     1u
#define MC02_CAN3_ID_TRACK_LEFT      2u
#define MC02_CAN3_ID_JOINT_RIGHT     3u
#define MC02_CAN3_ID_JOINT_LEFT      4u
#define MC02_CAN3_ID_DIAL_RESERVED   5u
#define MC02_CAN3_MASTER_ID          0x000u
#define MC02_CAN3_REGISTER_ID        0x7FFu
#define MC02_CAN3_READ_MAGIC         0x33u
#define MC02_CAN3_CTRL_MAGIC         0x55u /* 禁止 */
#define MC02_CAN3_SAVE_MAGIC         0xAAu /* 禁止 */
/* 本轮活动设备 1-4（履带1/2、关节3/4）；拨弹 ID5 只保留量程配置，不参与扫描/运动 */
#define MC02_CAN3_ACTIVE_DEV_MASK    ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 4))
#ifdef MC02_CAN_ID_TOOL
/* 改号工具（只读/写共用）：允许扫描/访问旧1..8地址；禁止任何 MIT 运动帧 */
#define MC02_CAN3_TOOL_DEV_MASK      ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | \
                                      (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8))
#define MC02_CAN3_MOTION_DEV_MASK    0u
#define MC02_CAN3_READ_DEV_MASK      MC02_CAN3_TOOL_DEV_MASK
#else
#define MC02_CAN3_TOOL_DEV_MASK      MC02_CAN3_ACTIVE_DEV_MASK
#define MC02_CAN3_MOTION_DEV_MASK    MC02_CAN3_ACTIVE_DEV_MASK
#define MC02_CAN3_READ_DEV_MASK      MC02_CAN3_ACTIVE_DEV_MASK
#endif

/* 达妙量程：PMAX 12.5 rad；履带(1/2)与拨弹(5) DM4310 VMAX 30/TMAX 10；
 * 关节(3/4) DM4340 VMAX 10/TMAX 28。 */
#define MC02_DM_PMAX_RAD             12.5f
#define MC02_DM4310_VMAX_RADPS       30.0f
#define MC02_DM4310_TMAX_NM          10.0f
#define MC02_DM4340_VMAX_RADPS       10.0f
#define MC02_DM4340_TMAX_NM          28.0f

typedef enum {
    MC02_CAN_OK = 0,
    MC02_CAN_REJECT_FRAME_TYPE, /* 非经典/标准数据帧 */
    MC02_CAN_REJECT_ID,         /* 本总线非白名单 ID */
    MC02_CAN_REJECT_DLC,        /* 长度不符 */
    MC02_CAN_REJECT_PAYLOAD     /* ID 合法但负载/设备号/读写类型非法 */
} Mc02CanVerdict;

typedef struct {
    uint16_t angle_raw;
    int16_t rpm;
    int16_t current_raw;
    uint8_t temp_c;
} Mc02C620Feedback;

typedef struct {
    uint8_t device;
    uint8_t status;      /* data[0] >> 4: 0=失能,1=使能,>1=故障 */
    uint8_t mos_temp;
    uint8_t rotor_temp;
    uint16_t pos_raw;
    uint16_t vel_raw;
    uint16_t torque_raw;
    float position_rad;
    float velocity_radps;
    float torque_nm;
} Mc02DamiaoFeedback;

bool Mc02Can_DamiaoRange(uint8_t dev, float *pmax, float *vmax, float *tmax);

/* 返回 0=放行，否则拒绝原因。data 可为 NULL 时按全零负载检查（仅当负载不参与判断）。 */
Mc02CanVerdict Mc02Can_CheckRx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data, bool classic_std);
Mc02CanVerdict Mc02Can_CheckTx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data);

/* C620/C610/GM6020 反馈：ID 0x201..0x208（angle/rpm/current/temp 同布局） */
bool Mc02Can_DecodeC620(uint16_t id, const uint8_t data[8], Mc02C620Feedback *out);
/* 组电流指令（大端 int16 x4），用于 0x200(ID1-4) 或 0x1FF(ID5-8/GM6020) */
void Mc02Can_EncodeC620Group(const int16_t current[4], uint8_t out[8]);
/* TASK-021 组帧隔离：CAN1 四麦轮→0x200，左/右摩擦轮→0x1FF 第1/2槽（3/4槽零）；
 * CAN2 历史单板左/右/上龙门架→0x200 前三槽（第4槽零），自锁→0x1FF 第1槽、Pitch→0x1FF 第4槽。
 * 注意：该函数仅为历史单板/旧专项保留；TASK-034 双板板2必须使用Mc02Can_BuildCan2UpperFrames。 */
void Mc02Can_BuildCan1Frames(const int16_t wheels[4], const int16_t friction[2],
                             uint8_t grp200[8], uint8_t grp1ff[8]);
/* TASK-029 第8节 双板板2 CAN1：左摩擦轮ID1(0x201,0x200槽1)、右摩擦轮ID2(0x202,0x200槽2)；
 * 槽3/4置零；旧0x205/0x206反馈与0x1FF指令不作为板2有效摩擦轮。 */
int Mc02Can_Can1FrictionSlot(uint16_t id); /* 0=左ID1,1=右ID2,-1=非摩擦轮 */
void Mc02Can_BuildCan1FrictionFrames(const int16_t friction[2], uint8_t grp200[8]);
void Mc02Can_BuildCan2Frames(const int16_t gantry[3], int16_t lock_cmd,
                             int16_t pitch_cmd, uint8_t grp200[8], uint8_t grp1ff[8]);
/* TASK-034 板2 CAN2 上装模式与组帧（双板板2新映射）：
 * UNKNOWN(上电默认/未确认) 禁止输出；VOLTAGE 0x1FF=[Pitch,自锁,0,0], 0x1FE全零；
 * CURRENT 0x1FE=[Pitch,0,0,0], 0x1FF=[0,自锁,0,0]；0x200=[左,右,上,0]。
 * 输出大端int16四槽；任一指针为空或模式非法时返回false并清零三个输出。 */
typedef enum {
    MC02_CAN2_PITCH_MODE_UNKNOWN = 0,
    MC02_CAN2_PITCH_MODE_VOLTAGE = 1,
    MC02_CAN2_PITCH_MODE_CURRENT = 2
} Mc02Can2PitchMode;
void Mc02Can_SetCan2PitchMode(Mc02Can2PitchMode mode);
Mc02Can2PitchMode Mc02Can_GetCan2PitchMode(void);
bool Mc02Can_BuildCan2UpperFrames(const int16_t gantry[3], int16_t lock_cmd,
                                  int16_t pitch_cmd, Mc02Can2PitchMode mode,
                                  uint8_t grp200[8], uint8_t grp1fe[8], uint8_t grp1ff[8]);

/* 达妙 MIT 控制帧编码（量程显式给出）与按设备默认量程编码 */
bool Mc02Can_EncodeDamiaoMIT(float position_rad, float velocity_radps, float kp, float kd,
                             float torque_nm, float pmax, float vmax, float tmax,
                             uint8_t out[8]);
bool Mc02Can_EncodeDamiaoMITDevice(uint8_t dev, float position_rad, float velocity_radps,
                                   float kp, float kd, float torque_nm, uint8_t out[8]);
/* 达妙只读查参请求 0x7FF DLC4 [dev,0,0x33,rid] */
bool Mc02Can_EncodeDamiaoRead(uint8_t dev, uint8_t rid, uint8_t out[4]);
/* 达妙 Master0 反馈/查参应答解码 */
bool Mc02Can_DecodeDamiaoFeedback(const uint8_t data[8], Mc02DamiaoFeedback *out);
/* CAN2 反馈帧号 -> 内部逻辑槽 0..4（左/右/上龙门架、自锁、Pitch），非法返回 -1。
 * 注意：双板板2新映射下0x205是Pitch(逻辑槽4)、0x206是自锁(逻辑槽3)，0x204/0x207/0x208拒绝；
 * 历史单板映射下0x205是自锁(3)、0x208是Pitch(4)。逻辑槽3/4与线上槽位/地址的区别由组帧函数处理。 */
int Mc02Can_Can2FeedbackSlot(uint16_t id);

/* 允许只读查询的 RID：与控制专项 lns 核心/详细寄存器表一致，拒绝 0xee 等未列项 */
bool Mc02Can_RidAllowedRead(uint8_t rid);

#endif
