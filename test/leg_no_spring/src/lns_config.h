#ifndef LNS_CONFIG_H
#define LNS_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/* TASK-020/021 MC02 无气弹簧后腿专项配置。
 * CAN3: 右履带1/左履带2 DM4310，右后腿3/左后腿4 DM4340 MIT1 Master0；
 * 拨弹预留 ID5 本轮不扫描/不控制。CAN1 四麦轮反馈监测，CAN2 上装忽略。
 * 统一伸腿坐标 x 增大 = 伸腿/抬车尾：左4位置码增大，右3位置码减小（C板物理方向保留）。 */

#define LNS_BUS                  3u /* MC02 CAN3 */
/* TASK-020：实车可能先只接两后腿关节；可用构建参数 --define 置 0 生成仅关节模式，
 * 默认 1 保持 C 板完整四轮+双履带回购保护。 */
#ifndef LNS_TRACKS_PRESENT
#define LNS_TRACKS_PRESENT       1u
#endif
#ifndef LNS_WHEELS_PRESENT
#define LNS_WHEELS_PRESENT       1u
#endif

/* TASK-021 角色位图：bit = device_id - 1（ID1..4 → bit0..3） */
static inline uint8_t lns_dev_bit(uint8_t dev) { return (uint8_t)(1u << (dev - 1u)); }
#define LNS_MASK_LEGS   ((uint8_t)(lns_dev_bit(LNS_ID_LEFT) | lns_dev_bit(LNS_ID_RIGHT)))
#define LNS_MASK_TRACKS ((uint8_t)(lns_dev_bit(LNS_TRACK_ID_LEFT) | lns_dev_bit(LNS_TRACK_ID_RIGHT)))
#define LNS_MASK_POLL   ((uint8_t)(LNS_MASK_LEGS | (LNS_TRACKS_PRESENT ? LNS_MASK_TRACKS : 0u)))
#define LNS_ID_LEFT              4u /* 左后腿 DM4340 (物理左, 原7) */
#define LNS_ID_RIGHT             3u /* 右后腿 DM4340 (物理右, 原8) */
#define LNS_MASTER_ID            0u
#define LNS_SIGN_LEFT            (+1)   /* 左 4：伸腿码增大 */
#define LNS_SIGN_RIGHT           (-1)   /* 右 3：伸腿码减小 */
#define LNS_MODE_MIT             1u
#define LNS_SW_VERSION           0x30323037u
#define LNS_PMAX_RAD             12.5f
#define LNS_VMAX_LEFT_RADPS      10.0f
#define LNS_VMAX_RIGHT_RADPS     10.0f
#define LNS_TMAX_NM              28.0f

#define LNS_TRACK_ID_LEFT        2u /* 左履带 DM4310 (原5) */
#define LNS_TRACK_ID_RIGHT       1u /* 右履带 DM4310 (原6) */
#define LNS_TRACK_PMAX_RAD       12.5f
#define LNS_TRACK_VMAX_RADPS     30.0f
#define LNS_TRACK_TMAX_NM        10.0f
#define LNS_WHEEL_COUNT          4
#define LNS_WHEEL_FEEDBACK_BASE  0x201u

#define LNS_TIMEOUT_RID          9u
#define LNS_TIMEOUT_EXPECT_RAW   400u

/* 预检必查的只读寄存器；另在 BOOT 盘点/详细快照中读取 TASK/C0DEX-003 所列详细 RID。 */
#define LNS_REG_RIDS {8u, 7u, 10u, 14u, 21u, 22u, 23u, 9u}
#define LNS_REG_COUNT            8u
/* 详细只读快照（不强制数值，仅记录/供 SWD 检查；后腿仍只读）。 */
#define LNS_DETAIL_RIDS {1u, 3u, 13u, 16u, 17u, 18u, 19u, 20u, 24u, 30u, 60u, 80u, 81u}
#define LNS_DETAIL_COUNT         13u

/* 时序 */
#define LNS_TICK_US              4000u
#define LNS_BATCH_US             4000u
#define LNS_OFF_SLOT_US          850u
#define LNS_RADIO_TIMEOUT_US     100000u
#define LNS_STILL_ROUNDS         16u
#define LNS_PREFLIGHT_ROUNDS     16u

/* 控制参数候选 */
#define LNS_KP_NM_PER_RAD        40.0f
#define LNS_KD_NM_PER_RADPS      2.0f
#define LNS_KD_LOWER_NM_PER_RADPS 8.0f /* 回程正支撑制动阻尼候选（防止重力自由落下） */
#define LNS_LOWER_REVERSE_MAX_NM 0.8f
#define LNS_RETRACT_KD_NM_PER_RADPS 6.0f /* 双腿收腿端点制动阻尼，抑制过冲 */
#define LNS_RETRACT_ARRIVE_TOL_RAD 0.0087266463f /* 双腿收腿端点容差 0.5° */
#define LNS_RETRACT_REVERSE_BRAKE_RAD 0.0139626340f /* TASK-005：双腿收腿非预期回退 0.8° 先制动暂停推进 */
#define LNS_RETRACT_REVERSE_BRAKE_MS 1500u /* 暂停推进持续 600 ms 仍未恢复则受控退出 */
#define LNS_RETRACT_REVERSE_TOL_RAD 0.0349065850f /* TASK-005：反向 2.0° 失败退出 */
#define LNS_RETRACT_LOWER_WINDOW_RAD 0.0087266463f /* TASK-005：回落端自然下垂挡块安全余量 0.5° */
#define LNS_RETRACT_UNLOAD_TORQUE_NM 0.30f
#define LNS_RETRACT_POWER_BYPASS 1u
#define LNS_RETRACT_WHEEL_MAX_TRAVEL_M 0.50f /* 双腿收腿工况放宽四轮累计位移 */
#define LNS_RETRACT_WHEEL_SIDE_DIFF_M  0.20f /* 双腿收腿工况放宽左右/同侧轮差 */ /* 用户临时授权：仅双腿收腿观察旁路功率测量，日志显式标记 */ /* 恢复调试配置：双腿收腿 SETTLE 卸载门槛 0.30 N·m */
/* 双腿收腿分侧前馈/限幅（按用户要求左右分别调节；左腿轻/响应快，降前馈和限幅，
 * 右腿重/滞后，提高前馈爬升率并保留 8.5 N·m 上限） */
#define LNS_RETRACT_FF_RATE_LEFT_NMPS   6.0f
#define LNS_RETRACT_FF_RATE_RIGHT_NMPS  4.0f
#define LNS_RETRACT_LIMIT_LEFT_NM       6.2f
#define LNS_RETRACT_LIMIT_RIGHT_NM      7.5f /* 用户 2026-12-22 指定：右腿收腿限幅 6.5→7.5 N·m 以到达新标定端 */ /* 50° 重新平衡：右侧 5.8→6.2 N·m，与左侧一致，低于组档 8.5 */
#define LNS_RETRACT_TRIM_FF_RATE_NMPS   0.8f /* 响应后低速修正默认 */
#define LNS_RETRACT_TRIM_LEFT_NMPS      1.2f /* 实测左慢右快：左低速修正加快 */
#define LNS_RETRACT_TRIM_RIGHT_NMPS     1.0f
#define LNS_RETRACT_FF_BACKOFF_NMPS     0.4f
#define LNS_RETRACT_END_TRIM_NMPS       3.0f /* 末端落后侧前馈快速加强 */ /* 运动中负误差时缓慢撤前馈，保持重力支撑 */ /* 实测左慢右快：右低速修正减慢 */
#define LNS_RETRACT_ABS_MARGIN_RAD      0.0261799388f /* 离实测机械绝对限位保留 1.5° 裕量 */
/* 端点前减速：最后 5° 线性降到 ≤0.2 rad/s，接近目标 ≤0.03 rad/s，避免高速制动触发 LIMIT */
#define LNS_RETRACT_SLOW_DIST_RAD       0.0087266463f /* 端前减速区缩至最后 0.5°，降低端前阻力 */
#define LNS_RETRACT_SLOW_SPEED_RADPS    0.20f
#define LNS_RETRACT_END_SPEED_RADPS     0.08f
/* 按实际位置的端点主动制动回退（双腿收腿）：距离目标 2° 内按速度/过冲量附加反向制动 */
#define LNS_RETRACT_BRAKE_DIST_RAD      0.0349065850f
#define LNS_RETRACT_BRAKE_MIN_SPEED_RADPS 0.20f /* 端前主动制动在高速时启用，低速接近不施加阻力 */
#define LNS_RETRACT_BRAKE_KV_NM_PER_RADPS 4.0f
#define LNS_RETRACT_BRAKE_KP_NM_PER_RAD   40.0f
#define LNS_RETRACT_OVERSHOOT_KP_NM_PER_RAD 60.0f
#define LNS_RETRACT_OVERSHOOT_KV_NM_PER_RADPS 10.0f
#define LNS_RETRACT_BRAKE_SLEW_NMPS      30.0f /* 端点主动制动允许的快速卸载变化率 */
#define LNS_RETRACT_LOWER_FF_RATE_NMPS   2.0f /* 双腿收腿回落到 home 后支撑前馈受控卸载率 */
#define LNS_RETURN_SPEED_TARGET_RADPS    0.30f /* TASK-005 回落目标速度 */
#define LNS_RETURN_SPEED_BRAKE_RADPS     0.30f /* 实际回落超此速度加强制动 */
#define LNS_RETURN_SPEED_TRIP_RADPS      0.60f /* 实际回落超此速度持续 40 ms 故障 */
#define LNS_RETURN_SPEED_TRIP_MS         40u
#define LNS_RETURN_BRAKE_KV_NM_PER_RADPS 20.0f
#define LNS_ENVELOPE_BRAKE_KV_NM_PER_RADPS 12.0f /* 实际速度超安全包络时的有界制动 */
#define LNS_ENVELOPE_BRAKE_MAX_NM 4.5f
#define LNS_RETURN_BRAKE_SLEW_NMPS       20.0f /* 回落超速制动允许的快速建力变化率 */
#define LNS_RETURN_SYNC_KP_NM_PER_RAD    18.0f /* 大行程回落差动同步：低位侧增加支撑 */
#define LNS_RETURN_SYNC_KD_NM_PER_RADPS  3.0f  /* 回落差动速度阻尼 */
#define LNS_RETURN_SYNC_MAX_NM           2.5f  /* 回落差动同步修正限幅 */

/* 3 位档位索引：0=0.5、1=1.5、2=2.5、3=3.0 N·m 仅单轴空载诊断（逐级验证）；
 * 4=8.5 N·m 仅双腿承重伸腿默认。单轴/双腿档不得混用；12 N·m 未开放。 */
#define LNS_GEAR_COUNT           5u
#define LNS_ALLOWED_GEAR_MASK    0x1Fu
#define LNS_GEAR_FREE_NM         0.5f
#define LNS_GEAR_SINGLE1_NM      1.5f
#define LNS_GEAR_SINGLE2_NM      2.5f
#define LNS_GEAR_SINGLE3_NM      3.0f
#define LNS_GEAR_LOAD_NM         8.5f

/* TASK-020 MC02 五档速度：0=0.5, 1=1.0, 2=1.5, 3=0.3, 4=0.6 rad/s（保留原编号兼容旧日志） */
#define LNS_SPEED_TIERS          5u
#define LNS_SPEED_IDX_0P5        0u
#define LNS_SPEED_IDX_1P0        1u
#define LNS_SPEED_IDX_1P5        2u
#define LNS_SPEED_IDX_0P3        3u
#define LNS_SPEED_IDX_0P6        4u
static inline float lns_speed_limit(unsigned tier)
{
    static const float v[LNS_SPEED_TIERS] = {0.5f, 1.0f, 1.5f, 0.3f, 0.6f};
    return v[tier < LNS_SPEED_TIERS ? tier : LNS_SPEED_IDX_0P5];
}
static inline float lns_speed_freeze(unsigned tier)
{
    static const float v[LNS_SPEED_TIERS] = {0.75f, 1.35f, 1.8f, 0.5f, 0.85f};
    return v[tier < LNS_SPEED_TIERS ? tier : LNS_SPEED_IDX_0P5];
}
static inline float lns_speed_trip(unsigned tier)
{
    static const float v[LNS_SPEED_TIERS] = {0.9f, 1.6f, 2.0f, 0.8f, 1.0f};
    return v[tier < LNS_SPEED_TIERS ? tier : LNS_SPEED_IDX_0P5];
}
static inline float lns_speed_severe(unsigned tier)
{
    static const float v[LNS_SPEED_TIERS] = {1.1f, 1.9f, 2.4f, 1.0f, 1.2f};
    return v[tier < LNS_SPEED_TIERS ? tier : LNS_SPEED_IDX_0P5];
}
/* 行程档（4 位）：0=5°,1=10°,2=15°,3=20°,4=30°,5=40°,6=45°,7=50°,8=60°；60° 由绝对安全限位裁剪。 */
#define LNS_TRAVEL_OPTIONS       9u
static inline float lns_travel_rad(unsigned idx)
{
    static const float deg[LNS_TRAVEL_OPTIONS] = {5.0f, 10.0f, 15.0f, 20.0f, 30.0f, 40.0f, 45.0f, 50.0f, 60.0f};
    if (idx >= LNS_TRAVEL_OPTIONS) idx = 0u;
    return deg[idx] * 0.017453292519943295f;
}
/* 诊断窗口：物理/软件限位由现场实测后配置；首轮 5° 目标允许约 +2° 过量窗口。 */
#define LNS_WINDOW_EXTRA_RAD     0.0349065850f /* 正式：目标+2° 诊断窗口 */
#define LNS_HOME_TOL_RAD         0.0087266463f /* 0.5° 回收端 home 容差 */
#define LNS_HANDOVER_ZONE_RAD    0.0349065850f /* 回落末端承托交接区 2°：仅此区预测越下沿豁免 */

#define LNS_LOWER_SPEED_RADPS    0.5f
#define LNS_LOWER_NEAR_SPEED_RADPS 0.18f
#define LNS_LOWER_NEAR_DIST_RAD  0.0174532925f /* 近 home 最后 1° 限速 */
#define LNS_ARRIVE_TOL_RAD       0.0087266463f /* 0.5° 端点容差候选 */
#define LNS_ARRIVE_SPEED_RADPS   0.05f
#define LNS_ARRIVE_MS            100u
#define LNS_HOLD_MS              1000u
#define LNS_SETTLE_MS            100u

#define LNS_ACCEL_RADPS2         5.0f
#define LNS_DECEL_RADPS2         5.0f /* a_verified 候选，按工装/实车制动实测修改 */
#define LNS_STOP_DELAY_S         0.020f
#define LNS_STOP_MARGIN_RAD      0.0017453293f /* 0.1° */
#define LNS_LIMIT_PRED_GRACE_MS  200u
#define LNS_PRED_BRAKE_KV_NM_PER_RADPS 8.0f /* 预测越界制动阻尼 */ /* 预测越界先制动，持续超时仍无法制动才故障 */
#define LNS_LEAD_MAX_RAD         0.0087266463f /* 0.5° 参考超前夹紧 */
#define LNS_REF_RETREAT_RADPS    0.30f /* 慢侧回退时共同参考合法下降速率上限 */
#define LNS_RETRACT_RELEASE_GRACE_MS 2500u /* 双腿收腿回落前馈释放过渡有界豁免时间 */
#define LNS_RETRACT_RELEASE_MIN_NMPS 1.0f /* 预计前馈释放平均最小速率（用于有界豁免预算） */
#define LNS_RETRACT_RELEASE_MARGIN_MS 800u

#define LNS_DIFF_SLOW_RAD        0.0174532925f /* 正式承重：1° 开始减速领先侧 */
#define LNS_DIFF_STOP_RAD        0.0349065850f /* 正式承重：2° 停止共同参考推进 */
#define LNS_DIFF_LOCK_MS         150u
#define LNS_DIFF_HARD_RAD        0.0523598776f /* 正式承重：3° 立即重大失同步 */
#define LNS_RETRACT_DIFF_SLOW_RAD 0.0261799388f /* 架空收腿候选：1.5° 减速 */
#define LNS_RETRACT_DIFF_STOP_RAD 0.0523598776f /* 架空收腿候选：3° 停止共同进度/有界追赶 */
#define LNS_RETRACT_DIFF_HARD_RAD 0.0872664626f /* 架空收腿候选：5° 立即故障 */
#define LNS_RETRACT_LOWER_DIFF_HARD_RAD 0.1745329252f /* 失败回落阶段允许的角差硬阈值 10°（承载交接瞬态） */
#define LNS_RETRACT_CATCHUP_MS 2500u
#define LNS_SYNC_PRE_SLOW_RAD            0.0087266463f /* 0.5° 即开始对领先侧限速（更早） */
#define LNS_SYNC_LEAD_VMAX_RADPS         0.18f /* 1.5° 减速带内领先侧速度上限 */
#define LNS_SYNC_LEAD_KV_NM_PER_RADPS    15.0f /* 领先侧超速制动增益 */
#define LNS_SYNC_LEAD_BRAKE_MAX_NM       3.0f /* 领先侧限速制动最大幅度 */
#define LNS_CATCHUP_BRAKE_KP_NM_PER_RAD  40.0f /* 追赶领先侧超保持参考的主动制动 */
#define LNS_CATCHUP_BRAKE_KV_NM_PER_RADPS 10.0f /* 追赶领先侧速度阻尼制动 */
#define LNS_CATCHUP_BRAKE_MAX_NM         4.0f /* 追赶制动最大幅度，避免反向拉腿 */ /* 架空收腿 3° 停止推进后，领先侧独立保持、落后侧有界追赶最长时间 */
#define LNS_SYNC_BIAS_NM_PER_RAD 0.0f /* TASK-005：删除 200 N·m/rad 叠加同步减矩 */

#define LNS_PRELOAD_MAX_MS       3000u
#define LNS_PRELOAD_RESPOND_RAD  0.0008726646f /* 0.05° 收到实际运动响应 */
#define LNS_FF_RATE_NMPS         5.0f /* 前馈/力矩斜坡 4-6 默认 5 */
#define LNS_FF_RATE_AFTER_NMPS   1.0f
#define LNS_FF_DOWN_NMPS         5.0f /* 实际领先参考时降低前馈，避免支撑力矩过冲 */
#define LNS_FF_ERR_RAD           0.0005f
#define LNS_SLEW_NMPS            5.0f

#define LNS_STALL_FRACTION       0.95f
#define LNS_STALL_MOVE_RAD       0.0034906585f /* 0.2° 同向净进展不足 */
#define LNS_STALL_MS             1000u
#define LNS_STALL_FB_RATIO       0.5f
#define LNS_TRACK_WARN_MS        50u
#define LNS_LOWER_FOLLOW_ERR_RAD 0.0436332313f /* 2.5° 回落长期不跟随（含 PD 建力滞后） */
#define LNS_LOWER_FOLLOW_MS      1000u /* TASK-005：回落跟随计时 1 s */
#define LNS_LOWER_FOLLOW_MOVE_RAD 0.0017453293f /* TASK-005：1 s 内净进展 0.1° 重置 */
#define LNS_REVERSE_TOL_RAD      0.0087266463f /* 0.5° 非期望反向位移 */

#define LNS_OVERLOAD_MARGIN_NM   1.0f
#define LNS_OVERLOAD_MS          50u
#define LNS_SEVERE_MARGIN_NM     3.0f /* 反馈 > 选档 + 3 N·m 立即严重过载 */
#define LNS_HIGH_TORQUE_FRACTION 0.80f
#ifndef LNS_HIGH_TORQUE_MS

/* TASK-008 全程五次多项式 + 经验前馈拟合（无簧架空初值） */
#define LNS_SMOOTH_FIT_BASE_RAW_LEFT   36699u
#define LNS_SMOOTH_FIT_BASE_RAW_RIGHT  27453u
#define LNS_SMOOTH_FIT_MAX_DEG         54.04f
#define LNS_SMOOTH_FF_SLEW_UP_NMPS     6.0f
#define LNS_SMOOTH_FF_SLEW_DOWN_NMPS   3.0f
#define LNS_SMOOTH_LOWER_BLEND_MS      1800u
#define LNS_SMOOTH_T_MARGIN            1.10f
#define LNS_SMOOTH_ALPHA_RATE          5.0f /* alpha 每秒最大变化 */
#define LNS_SMOOTH_LAG_FULL_RAD        0.0261799388f /* 0.5°起降，滞后2°时 alpha 降到 0 */
#define LNS_HIGH_TORQUE_TOTAL_MS       30000u /* 累计高力矩独立记录/上限候选 */
#define LNS_HIGH_TORQUE_MS       15000u /* TASK-006 复核：50°/0.3 rad/s 长行程低温和约 10→15 s，仍高于 0.8 限幅累计 */
#endif

#define LNS_TEMP_WARN_C          55u
#define LNS_TEMP_STOP_C          80u
#define LNS_TEMP_RESUME_HYST_C   3u
#define LNS_WHEEL_TEMP_TRIP_C    80u
#define LNS_TRACK_QUIET_RADPS    0.15f
#define LNS_LEG_QUIET_RADPS      0.05f

#define LNS_VOLTAGE_WARN_MIN_V   20.5f
#define LNS_VOLTAGE_WARN_MAX_V   25.5f
#define LNS_VOLTAGE_MIN_V        20.0f
#define LNS_VOLTAGE_MAX_V        26.0f

/* 50 W 全底盘功率预算（CODEX-004）：实测输入功率与失效/时效。 */
#define LNS_POWER_WORK_W         40.0f /* 正常控制目标，达此开始限制加力/速度 */
#define LNS_POWER_RESUME_W       38.0f /* 离开功率限制的滞回 */
#define LNS_POWER_LOWER_W        46.0f /* 接近上限：停止抬升并受控回落 */
#define LNS_POWER_HARD_W         50.0f /* 超过总预算：重大故障锁存 */
#define LNS_POWER_STALE_US       20000u /* 50 Hz 最小更新时效候选 */

/* 四轮滚动：不再使用所有车轮移动 10 mm 即故障。5° 小步按工装滚动余量设置边界，
 * 同时记录每轮位移、左右差以及左右各自前后轮相对滚量。 */
#define LNS_WHEEL_SPEED_TRIP_RPM 36.0f
#define LNS_WHEEL_MAX_TRAVEL_M   0.08f
#define LNS_WHEEL_SIDE_DIFF_M    0.03f
#define LNS_WHEEL_REDUCTION      19.2032086f
#define LNS_WHEEL_RADIUS_M       0.07625f

/* 姿态：实车 IMU 未标定前 attitude.valid=false 时只记录不触发；
 * 标定后按 pitch/roll 保护（候选初值）。 */
#define LNS_ROLL_SLOW_RAD        0.0349065850f /* 2° 降速 */
#define LNS_ROLL_STOP_RAD        0.0523598776f /* 3° 持续 100 ms 停止推进/受控回落 */
#define LNS_ROLL_STOP_MS         100u
#define LNS_ROLL_SEVERE_RAD      0.0872664626f /* 5° 重大故障 */
#define LNS_PITCH_DEV_RAD        0.0523598776f /* 偏离预期 3° */
#define LNS_PITCH_DEV_MS         150u
#define LNS_PITCH_COEF           0.62f /* 车架前倾角≈0.62×伸腿角（几何量级估计） */

#define LNS_JUMP_NOISE_RAD       0.0015f
#define LNS_QUANT_RAD            (2.0f * LNS_PMAX_RAD / 65535.0f)

#define LNS_WAIT_TIMEOUT_MS      10000u
#define LNS_HOLD_DRIFT_RAD       0.0174532925f /* 保持漂移 1° */
#define LNS_STOP_ANCHOR_TOL_RAD  0.0087266463f /* 失能前锚点到停机后 0.5° */
#define LNS_UNLOAD_TORQUE_NM     0.15f
#define LNS_UNLOAD_FB_NM         0.30f
#define LNS_PRELOAD_REQ_RAD      0.0087266463f /* 预载小请求 0.5°（不超过超前量） */
/* 单轴架空空载对照（gear0 0.5 N·m 单轴模式）：低力矩低速小行程候选 */
#define LNS_SINGLE_TRAVEL_MAX_RAD 0.0523598776f /* 3° 上限（TASK-003 1–3° 小步） */
#define LNS_SINGLE_SPEED_RADPS   0.20f /* 0.2 rad/s 上限 */
#define LNS_SINGLE_LOWER_SPEED_RADPS 0.10f /* 单轴空载回落低速候选，允许反向回拉至选档 */
#define LNS_SINGLE_RETURN_TOL_RAD  0.0174532925f /* 单轴空载静摩擦落点容差 1°（仍受软窗口保护） */
/* 现场 2026-12-20 实测收腿目标/物理限位（左右手动收腿后 15 s 稳定读数）：
 * 左7 raw=33992, 右8 raw=30017。双腿 8.5 N·m + 收腿方向时的绝对目标。 */
/* MC02 2026-12-22 重新标定（车体左偏、手工拉至收腿姿态读数）：左 34002 / 右 30090。
 * 原 C 板手动值 33992/30017 作为历史对照；仍在内侧保留 1.5°绝对安全+0.5°到位裕量。 */
#define LNS_RETRACT_TARGET_RAW_LEFT  34002u
#define LNS_RETRACT_TARGET_RAW_RIGHT 30090u
/* 当前爬坡收腿测试目标角（用户要求放大到 10°，仍取绝对限位与 10° 的较小值） */
#define LNS_RETRACT_RAMP_TARGET_RAD 0.3490658504f /* 用户要求本次目标 20° */
#define LNS_PAUSE_MAX_MS         2000u
#define LNS_PAUSE_DRIFT_RAD      0.0087266463f
#define LNS_EXTEND_MAX_MS        45000u
#define LNS_LOWER_MAX_MS         30000u
#define LNS_TOTAL_MAX_MS         100000u

#define LNS_IWDG_PRESCALER_DIV   64u
#define LNS_IWDG_RELOAD          250u

static inline float lns_sign(unsigned side)
{
    return side ? (float)LNS_SIGN_RIGHT : (float)LNS_SIGN_LEFT;
}

static inline uint8_t lns_device(unsigned side)
{
    return side ? (uint8_t)LNS_ID_RIGHT : (uint8_t)LNS_ID_LEFT;
}

static inline float lns_gear_nm(unsigned gear_idx)
{
    static const float g[LNS_GEAR_COUNT] = {LNS_GEAR_FREE_NM, LNS_GEAR_SINGLE1_NM,
                                            LNS_GEAR_SINGLE2_NM, LNS_GEAR_SINGLE3_NM,
                                            LNS_GEAR_LOAD_NM};
    return g[gear_idx < LNS_GEAR_COUNT ? gear_idx : 0u];
}

#endif
