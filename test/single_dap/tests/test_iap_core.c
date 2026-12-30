#include "../common/iap_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define HOST_STEP(s) printf("== %s\n", s)

static uint8_t flash_mem[IAP_FLASH_SIZE];
static unsigned erase_count, program_count, state_count;

static uint8_t *at(uint32_t addr) { return flash_mem + (addr - IAP_FLASH_BASE); }
static bool mock_erase(void *ctx, uint8_t slot)
{
    (void)ctx;
    uint32_t sb, ab;
    if (iap_slot_base(slot, &sb, &ab) == 0xFFu) return false;
    memset(at(sb), 0xFF, IAP_SLOT_SIZE);
    erase_count++;
    return true;
}
static bool mock_program32(void *ctx, uint32_t addr, const uint8_t data[32])
{
    (void)ctx;
    if ((addr & 31u) || addr < IAP_FLASH_BASE || addr + 32u > IAP_FLASH_BASE + IAP_FLASH_SIZE) return false;
    uint8_t *p = at(addr);
    for (unsigned i = 0; i < 32u; ++i) if (p[i] != 0xFFu) return false;
    memcpy(p, data, 32u);
    program_count++;
    return true;
}
static bool mock_write_state(void *ctx, const IapState *st)
{
    (void)ctx;
    uint32_t idx, seq;
    if (!iap_state_next_record(at(IAP_STATE_BASE), &idx, &seq)) return false;
    IapState rec = *st;
    rec.seq = seq; /* 状态记录序号由底层递增，避免应用/引导写重 */
    uint8_t buf[IAP_STATE_RECORD_SIZE];
    iap_state_encode(&rec, buf);
    memcpy(at(IAP_STATE_BASE + idx * IAP_STATE_RECORD_SIZE), buf, sizeof buf);
    state_count++;
    return true;
}
static void build_image(uint8_t *img, uint32_t size, uint32_t app_base, uint8_t seed)
{
    for (uint32_t i = 0; i < size; ++i) img[i] = (uint8_t)(seed + i * 7u);
    uint32_t sp = 0x24050000u, pc = app_base + 0x101u;
    memcpy(img + 0, &sp, 4); memcpy(img + 4, &pc, 4);
}
static void provision(uint8_t slot, const uint8_t *img, uint32_t size)
{
    const uint32_t crc = iap_crc32(img, size);
    uint32_t sb, ab;
    iap_slot_base(slot, &sb, &ab);
    memset(at(sb), 0xFF, IAP_SLOT_SIZE);
    uint8_t hdr[IAP_HEADER_SIZE];
    iap_make_header(hdr, IAP_ROLE_BOARD1, 0u, size, crc);
    memcpy(at(sb), hdr, 32);
    memcpy(at(sb + IAP_HEADER_TAIL_OFF), hdr + IAP_HEADER_TAIL_OFF, 32);
    memcpy(at(ab), img, size);
}

static uint32_t ex_calls, ex_last_arg, ex_last_value, ex_fail_at;
static uint32_t mock_exchange(void *ctx, uint8_t op, uint32_t arg, uint32_t value)
{
    (void)ctx;
    ex_calls++;
    if (op == IAP_OP_DATA) { ex_last_arg = arg; ex_last_value = value; }
    if (ex_fail_at && ex_calls == ex_fail_at) return (uint32_t)IAP_TIMEOUT;
    return (uint32_t)IAP_OK;
}
static int bridge_forward_test(void)
{
    uint8_t data[256];
    for (unsigned i = 0; i < sizeof data; ++i) data[i] = (uint8_t)(i ^ 0x5Au);
    IapPacket p; memset(&p, 0, sizeof p); p.op = IAP_OP_DATA; p.words = 64; p.arg = 0x40; p.value = 0; memcpy(p.data, data, 256);
    ex_calls = ex_last_arg = ex_last_value = ex_fail_at = 0;
    uint32_t st = iap_bridge_forward(&p, mock_exchange, NULL);
    if (st != IAP_OK || ex_calls != 64u || ex_last_arg != 0x40u + 63u * 4u) return 1;
    uint32_t w; memcpy(&w, data + 63*4, 4); if (ex_last_value != w) return 1;
    p.arg = 3u;
    if (iap_bridge_forward(&p, mock_exchange, NULL) != IAP_BAD_PACKET) return 1;
    p.arg = 0x40; p.value = 1u;
    if (iap_bridge_forward(&p, mock_exchange, NULL) != IAP_BAD_PACKET) return 1;
    IapPacket h; memset(&h, 0, sizeof h); h.op = IAP_OP_HELLO; h.arg = 123u; h.value = 0u;
    ex_calls = 0; st = iap_bridge_forward(&h, mock_exchange, NULL);
    return (st == IAP_OK && ex_calls == 1u) ? 0 : 1;
}

int main(void)
{
    memset(flash_mem, 0xFF, sizeof flash_mem);
    CHECK(iap_crc32("123456789", 9) == 0xCBF43926u);
    uint8_t img[1024], imgB[1024];
    build_image(img, sizeof img, IAP_APP_BASE_A, 1);
    build_image(imgB, sizeof imgB, IAP_APP_BASE_B, 7);
    HOST_STEP("镜像校验");
    provision(0, img, sizeof img);
    CHECK(iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 0));
    CHECK(!iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 1));
    CHECK(!iap_slot_valid(flash_mem, 0x1234, 0));
    uint8_t saved = at(IAP_APP_BASE_A + 100)[0];
    at(IAP_APP_BASE_A + 100)[0] ^= 0x55;
    CHECK(!iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 0));
    at(IAP_APP_BASE_A + 100)[0] = saved;
    uint8_t badsp[4] = {1,2,3,4};
    memcpy(at(IAP_APP_BASE_A), badsp, 4);
    CHECK(!iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 0));
    memcpy(at(IAP_APP_BASE_A), img, 8);
    CHECK(iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 0));

    HOST_STEP("UART包编码/解码/CRC/响应");
    uint8_t wire[600];
    uint8_t data256[256];
    for (unsigned i = 0; i < sizeof data256; ++i) data256[i] = (uint8_t)(i * 3u + 1u);
    size_t n = iap_wire_build(wire, sizeof wire, IAP_OP_DATA, 0x100u, 0u, data256, 64u);
    CHECK(n == 2u + 2u * (14u + 256u));
    IapPacket pkt;
    CHECK(iap_wire_decode(wire, n, &pkt));
    CHECK(pkt.op == IAP_OP_DATA && pkt.words == 64u && pkt.arg == 0x100u && pkt.value == 0u);
    CHECK(memcmp(pkt.data, data256, 256) == 0);
    wire[10] ^= 1u; CHECK(!iap_wire_decode(wire, n, &pkt)); wire[10] ^= 1u;
    for (size_t i = 0; i < n; ++i) if ((wire[i] & 0xE0u) == 0x00u && wire[i] < 0x80u) { printf("bad ascii leak\n"); break; }
    uint8_t resp[16];
    IapPacket req = {.op = IAP_OP_BEGIN, .words = 0, .arg = 0x1234u, .value = 0x99u};
    CHECK(iap_response_build(&req, (uint32_t)IAP_OK | (1u << IAP_STATUS_SLOT_SHIFT), resp) == 16u);
    CHECK(resp[0] == 0xE7 && resp[1] == 0xB1 && resp[2] == (IAP_OP_BEGIN | 0x80u) && resp[3] == 0u);
    CHECK(memcmp(resp + 4, &req.arg, 4) == 0);
    uint32_t status = 0; memcpy(&status, resp + 8, 4);
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && ((status >> 8) & 1u) == 1u);
    uint32_t crc = 0; memcpy(&crc, resp + 12, 4); CHECK(crc == iap_crc32(resp, 12));

    HOST_STEP("空Flash上电停留引导；首次上传槽A→尝试→确认");
    memset(flash_mem, 0xFF, sizeof flash_mem);
    IapBootPlan plan;
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(!plan.boot && !plan.write_state);
    IapFlashOps ops = {.ctx = NULL, .erase_slot = mock_erase, .program32 = mock_program32, .write_state = mock_write_state};
    IapUpdate u;
    iap_update_init(&u, flash_mem, &ops);
    CHECK((iap_update_command(&u, IAP_OP_BEGIN, sizeof img, iap_crc32(img, sizeof img)) & IAP_STATUS_MASK) == IAP_BAD_STATE);
    status = iap_update_command(&u, IAP_OP_HELLO, IAP_ROLE_BOARD1, 0u);
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && ((status >> 8) & 1u) == 0u);
    status = iap_update_command(&u, IAP_OP_BEGIN, sizeof img, iap_crc32(img, sizeof img));
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && ((status >> 8) & 1u) == 0u);
    for (uint32_t off = 0; off < sizeof img; off += 4u) {
        uint32_t w; memcpy(&w, img + off, 4);
        CHECK(iap_update_command(&u, IAP_OP_DATA, off, w) == IAP_OK);
    }
    status = iap_update_command(&u, IAP_OP_FINISH, sizeof img, iap_crc32(img, sizeof img));
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && u.reset_after);
    CHECK(iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 0));
    IapState st; uint32_t next_idx;
    CHECK(iap_state_find_latest(at(IAP_STATE_BASE), &st, &next_idx));
    CHECK(st.active_slot == 0 && !st.confirmed && st.attempts == 0 && st.size == sizeof img);
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && plan.write_state && plan.next_state.attempts == 1);
    CHECK(mock_write_state(NULL, &plan.next_state));
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && plan.write_state && plan.next_state.attempts == 2);
    CHECK(mock_write_state(NULL, &plan.next_state));
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && plan.write_state && plan.next_state.attempts == 3);
    CHECK(mock_write_state(NULL, &plan.next_state));
    /* 无另一有效槽：3次未确认后停留引导等待恢复 */
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(!plan.boot);
    CHECK(iap_confirm_active(flash_mem, mock_write_state, NULL));
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && !plan.write_state);

    HOST_STEP("上传槽B→未确认回滚到槽A");
    iap_update_init(&u, flash_mem, &ops);
    status = iap_update_command(&u, IAP_OP_HELLO, IAP_ROLE_BOARD1, 0u);
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && ((status >> 8) & 1u) == 1u);
    status = iap_update_command(&u, IAP_OP_BEGIN, sizeof imgB, iap_crc32(imgB, sizeof imgB));
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && ((status >> 8) & 1u) == 1u);
    for (uint32_t off = 0; off < sizeof imgB; off += 4u) {
        uint32_t w; memcpy(&w, imgB + off, 4);
        CHECK(iap_update_command(&u, IAP_OP_DATA, off, w) == IAP_OK);
    }
    status = iap_update_command(&u, IAP_OP_FINISH, sizeof imgB, iap_crc32(imgB, sizeof imgB));
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && u.reset_after);
    CHECK(iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 0) && iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 1));
    /* 3次启动未确认→回滚到槽A */
    for (int k = 0; k < 3; ++k) {
        iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
        CHECK(plan.boot && plan.slot == 1);
        CHECK(mock_write_state(NULL, &plan.next_state));
    }
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && plan.rollback && plan.write_state && plan.next_state.confirmed);
    CHECK(mock_write_state(NULL, &plan.next_state));
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && !plan.write_state);

    HOST_STEP("同版本CURRENT、中断升级保留旧槽、坏镜像拒绝");
    provision(1, imgB, sizeof imgB);
    /* 现在槽B已有imgB但状态active=A；再请求imgB到B应返回CURRENT */
    iap_update_init(&u, flash_mem, &ops);
    status = iap_update_command(&u, IAP_OP_HELLO, IAP_ROLE_BOARD1, 0u);
    CHECK((status & IAP_STATUS_MASK) == IAP_OK && ((status >> 8) & 1u) == 1u);
    status = iap_update_command(&u, IAP_OP_BEGIN, sizeof imgB, iap_crc32(imgB, sizeof imgB));
    CHECK((status & IAP_STATUS_MASK) == IAP_CURRENT && ((status >> 8) & 1u) == 1u);
    /* 中断升级：只写部分数据不FINISH，旧活动槽与状态不变 */
    iap_update_init(&u, flash_mem, &ops);
    status = iap_update_command(&u, IAP_OP_HELLO, IAP_ROLE_BOARD1, 0u);
    CHECK((status & IAP_STATUS_MASK) == IAP_OK);
    build_image(imgB, sizeof imgB, IAP_APP_BASE_B, 9);
    status = iap_update_command(&u, IAP_OP_BEGIN, sizeof imgB, iap_crc32(imgB, sizeof imgB));
    CHECK((status & IAP_STATUS_MASK) == IAP_OK);
    for (uint32_t off = 0; off < 64u; off += 4u) {
        uint32_t w; memcpy(&w, imgB + off, 4);
        CHECK(iap_update_command(&u, IAP_OP_DATA, off, w) == IAP_OK);
    }
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && !plan.write_state); /* 旧槽A仍启动 */
    CHECK(!iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 1));
    /* 坏镜像：CRC错/向量错在FINISH拒绝，不写状态 */
    iap_update_init(&u, flash_mem, &ops);
    iap_update_command(&u, IAP_OP_HELLO, IAP_ROLE_BOARD1, 0u);
    uint8_t bad[768]; build_image(bad, sizeof bad, IAP_APP_BASE_B, 3);
    bad[200] ^= 0xFFu; /* 数据坏但CRC用正确数据算 → 最终CRC不符 */
    status = iap_update_command(&u, IAP_OP_BEGIN, sizeof bad, iap_crc32(bad, sizeof bad) ^ 0x55u);
        CHECK((status & IAP_STATUS_MASK) == IAP_OK);
    for (uint32_t off = 0; off < sizeof bad; off += 4u) {
        uint32_t w; memcpy(&w, bad + off, 4);
        iap_update_command(&u, IAP_OP_DATA, off, w);
    }
    status = iap_update_command(&u, IAP_OP_FINISH, sizeof bad, iap_crc32(bad, sizeof bad) ^ 0x55u);
        CHECK((status & IAP_STATUS_MASK) == IAP_BAD_IMAGE);
    CHECK(!iap_slot_valid(flash_mem, IAP_ROLE_BOARD1, 1));
    iap_boot_plan(flash_mem, IAP_ROLE_BOARD1, &plan);
    CHECK(plan.boot && plan.slot == 0 && !plan.write_state);

    HOST_STEP("桥接转发（DATA逐字CAN exchange）与CAN ID");
    CHECK(bridge_forward_test() == 0);
    CHECK(iap_can_req_id(IAP_OP_HELLO) == 0x321u && iap_can_ack_id(IAP_OP_DATA) == 0x333u);
    uint8_t canbuf[8];
    iap_can_encode(0x11223344u, 0x55667788u, canbuf);
    uint32_t ca, cv; iap_can_decode(canbuf, &ca, &cv);
    CHECK(ca == 0x11223344u && cv == 0x55667788u);
    printf(fails ? "FAILED %d\n" : "ok iap core host tests\n", fails);
    return fails ? 1 : 0;
}
