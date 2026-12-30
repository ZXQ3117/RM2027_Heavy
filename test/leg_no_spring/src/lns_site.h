#ifndef LNS_SITE_H
#define LNS_SITE_H

/* 无气弹簧后腿专项现场核验位。旧 TASK-002 的 0x3f 来自装簧工况，不沿用；
 * 新构型必须由操作者按实测重新确认并全部置 1 才允许预检通过。 */
#define LNS_SITE_FIXTURE_SUPPORT  (1u << 0) /* 拆簧后独立承托/限落/断电开关及连接件确认 */
#define LNS_SITE_HOME_LIMITS      (1u << 1) /* 实测 home、机械极限、窗口、滚动余量确认 */
#define LNS_SITE_DIRECTION        (1u << 2) /* 7/8 伸腿方向与实物动作核对 */
#define LNS_SITE_POWER_LINK       (1u << 3) /* 电压/电流/功率测量链路与校准确认 */
#define LNS_SITE_WHEELS_ROLL      (1u << 4) /* 四轮自由滚动与工装轴距变化余量确认 */
#define LNS_SITE_TIMEOUT          (1u << 5) /* 驱动 TIMEOUT 实测及 RID9=400 回读 */
#define LNS_SITE_REQUIRED (LNS_SITE_FIXTURE_SUPPORT | LNS_SITE_HOME_LIMITS | \
                           LNS_SITE_DIRECTION | LNS_SITE_POWER_LINK | \
                           LNS_SITE_WHEELS_ROLL | LNS_SITE_TIMEOUT)
/* 用户现场确认机械/方向/行程/工装/时序后，先允许单轴 0.5 N·m 空载对照（暂不要求功率测量链路）；
 * 双腿承重 8.5 N·m 预检仍强制要求 LNS_SITE_POWER_LINK（需 0x3f）。 */
/* TASK-020：MC02 新板/新接线，旧 C 板 0x37 确认不作为 MC02 现场验收凭证。
 * 默认 0 仅允许 BOOT 只读盘点；现场逐项确认后以构建参数 -DLNS_SITE_MASK=... 开放运动。 */
#ifndef LNS_SITE_MASK
#define LNS_SITE_MASK 0x00u
#endif
#endif
