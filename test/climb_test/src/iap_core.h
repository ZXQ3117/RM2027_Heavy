/**
  * @file    iap_core.h
  * @brief   MC02 TASK-029 单DAP升级核心：H723分区、镜像校验、状态记录、CAN/UART协议与桥接逻辑（纯C，可主机测试）。
  */
#ifndef MC02_IAP_CORE_H
#define MC02_IAP_CORE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* H723VG 1MiB 单Bank，8个128KiB扇区：
 * 0x08000000-0x0801FFFF 引导(sector0)
 * 0x08020000-0x0807FFFF 槽A(sector1-3, 384KiB)
 * 0x08080000-0x080DFFFF 槽B(sector4-6, 384KiB)
 * 0x080E0000-0x080FFFFF 状态记录(sector7, 128KiB)
 * 每个槽头部512B，应用向量表位于槽基址+0x200；单Bank擦写停顿由主机等待。 */
#define IAP_FLASH_BASE        0x08000000u
#define IAP_FLASH_SIZE        0x00100000u
#define IAP_BOOT_SIZE         0x00020000u
#define IAP_SLOT_BASE_A       0x08020000u
#define IAP_SLOT_BASE_B       0x08080000u
#define IAP_SLOT_SIZE         0x00060000u
#define IAP_HEADER_SIZE       0x00000200u
#define IAP_APP_BASE_A        0x08020200u
#define IAP_APP_BASE_B        0x08080200u
#define IAP_STATE_BASE        0x080E0000u
#define IAP_STATE_SIZE        0x00020000u
#define IAP_STATE_RECORD_SIZE 32u
#define IAP_STATE_MAX_RECORDS (IAP_STATE_SIZE / IAP_STATE_RECORD_SIZE)
#define IAP_APP_MAX           (IAP_SLOT_SIZE - IAP_HEADER_SIZE)
#define IAP_APP_MIN           0x204u

#define IAP_HEADER_MAGIC      0x31415049u /* "IAP1" */
#define IAP_HEADER_TAIL_MAGIC 0x4C494154u /* "TAIL" */
#define IAP_HEADER_TAIL_OFF   480u        /* 0x1E0, 32字节对齐 */
#define IAP_ROLE_BOARD1       0x31443242u /* 板1应用角色标记 */
#define IAP_STATE_MAGIC       0x54415453u /* "STAT" */

/* 升级协议操作码与状态（状态值低8位；BEGIN/HELLO的高8位可携带目标槽号）。 */
enum { IAP_OP_HELLO = 1u, IAP_OP_BEGIN = 2u, IAP_OP_DATA = 3u, IAP_OP_FINISH = 4u };
enum { IAP_OK = 0, IAP_BAD_SIZE = 1, IAP_ORDER = 2, IAP_WRITE_ERROR = 3, IAP_BAD_IMAGE = 4,
       IAP_TIMEOUT = 5, IAP_BAD_PACKET = 6, IAP_BAD_STATE = 7, IAP_CURRENT = 8 };
#define IAP_STATUS_MASK 0x00FFu
#define IAP_STATUS_SLOT_SHIFT 8u
#define IAP_STATUS_SLOT_MASK 0x0100u
#define IAP_HELLO_AUTO_ENTER 0x41555434u /* "AUT4" 应用收到后复位入引导 */
#define IAP_HELLO_AUTO_RUN   0x52554E34u
#define IAP_HELLO_AUTO_CHECK 0x43484B34u

#define IAP_CAN_REQ_BASE 0x320u
#define IAP_CAN_ACK_BASE 0x330u

/** @brief 可持久化升级状态（32字节序列化记录）。 */
typedef struct {
    uint32_t seq;         /*!< 单调递增序号，扫描取最大有效记录。 */
    uint8_t active_slot;  /*!< 0=槽A,1=槽B,0xFF=无。 */
    uint8_t confirmed;    /*!< 当前槽是否已被应用启动确认。 */
    uint8_t attempts;     /*!< 当前未确认槽连续启动尝试次数。 */
    uint32_t version;     /*< 应用版本号（保留）。 */
    uint32_t size;        /*!< 当前镜像正文长度（不含512B头）。 */
    uint32_t crc32;       /*!< 当前镜像正文CRC32。 */
} IapState;

/** @brief 上电启动决策。 */
typedef struct {
    bool boot;            /*!< true=跳转plan.slot；false=停留引导等待升级。 */
    uint8_t slot;         /*!< 0=A,1=B。 */
    bool write_state;     /*!< 是否需要把next_state写入状态扇区。 */
    IapState next_state;  /*!< 待写入状态（write_state=true时有效）。 */
    bool rollback;        /*!< 本次由未确认槽回滚到另一槽。 */
} IapBootPlan;

uint32_t iap_crc32(const void *data, uint32_t len);
uint8_t iap_slot_base(uint8_t slot, uint32_t *slot_base, uint32_t *app_base);

/** @brief 读取/校验有效槽（头部magic/role/tail、向量表、尺寸、CRC32）。 */
bool iap_slot_valid(const uint8_t *flash, uint32_t role, uint8_t slot);
bool iap_payload_valid(const uint8_t *flash, uint32_t app_base, uint32_t size, uint32_t crc32);
void iap_make_header(uint8_t header[IAP_HEADER_SIZE], uint32_t role, uint32_t version,
                     uint32_t size, uint32_t crc32);
/** @brief 状态记录编解码；magic/CRC保护，损坏/截断记录被忽略。 */
void iap_state_encode(const IapState *st, uint8_t rec[IAP_STATE_RECORD_SIZE]);
bool iap_state_decode(const uint8_t rec[IAP_STATE_RECORD_SIZE], IapState *st);
bool iap_state_find_latest(const uint8_t *state_sector, IapState *out, uint32_t *next_index);
bool iap_state_next_record(const uint8_t *state_sector, uint32_t *index, uint32_t *seq);

/** @brief 根据状态和槽有效性计算启动/回滚计划（不写Flash）。 */
void iap_boot_plan(const uint8_t *flash, uint32_t role, IapBootPlan *plan);
/** @brief 将确认记录写入状态扇区（应用启动后调用；成功返回true）。 */
bool iap_confirm_active(const uint8_t *flash, bool (*write_state)(void *ctx, const IapState *st), void *ctx);

/** @brief UART协议：E7 B1 + 编码对；统一请求/响应格式。 */
typedef struct {
    uint8_t op;
    uint8_t words;
    uint32_t arg;
    uint32_t value;
    uint8_t data[256];
} IapPacket;
size_t iap_wire_build(uint8_t *wire, size_t cap, uint8_t op, uint32_t arg, uint32_t value,
                      const uint8_t *data, uint32_t words);
bool iap_wire_decode(const uint8_t *wire, size_t len, IapPacket *out);
bool iap_raw_decode(uint8_t *raw, size_t raw_len, IapPacket *out);
size_t iap_response_build(const IapPacket *req, uint32_t status, uint8_t out[16]);
bool iap_decode_pairs(uint8_t *p, uint32_t count);

/** @brief CAN3标准帧（0x320+op请求/0x330+op应答，8字节LE arg+value）。 */
uint16_t iap_can_req_id(uint8_t op);
uint16_t iap_can_ack_id(uint8_t op);
void iap_can_encode(uint32_t arg, uint32_t value, uint8_t out[8]);
void iap_can_decode(const uint8_t in[8], uint32_t *arg, uint32_t *value);

/** @brief 桥接转发：将解码后的UART请求经CAN3 exchange逐字转发。 */
typedef uint32_t (*IapExchangeFn)(void *ctx, uint8_t op, uint32_t arg, uint32_t value);
uint32_t iap_bridge_forward(const IapPacket *req, IapExchangeFn exchange, void *ctx);

/** @brief 引导端接收/写入升级状态机。 */
typedef struct {
    void *ctx;
    bool (*erase_slot)(void *ctx, uint8_t slot);
    bool (*program32)(void *ctx, uint32_t address, const uint8_t data[32]);
    bool (*write_state)(void *ctx, const IapState *st);
} IapFlashOps;
typedef struct {
    const uint8_t *flash; /* 指向0x08000000的只读映射（主机测试指向模拟缓冲） */
    IapFlashOps ops;
    uint8_t state;        /* 内部会话状态 */
    uint8_t target_slot;
    uint32_t length, crc;
    uint32_t next;
    uint8_t buffer[32];
    bool reset_after;     /* FINISH成功后请求复位启动新应用 */
} IapUpdate;
enum { IAP_ST_IDLE = 0, IAP_ST_CONNECTED, IAP_ST_RECEIVING, IAP_ST_COMPLETE };
void iap_update_init(IapUpdate *u, const uint8_t *flash, const IapFlashOps *ops);
uint32_t iap_update_command(IapUpdate *u, uint8_t op, uint32_t arg, uint32_t value);
#endif /* MC02_IAP_CORE_H */
