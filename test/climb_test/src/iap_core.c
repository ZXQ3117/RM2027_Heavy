/**
  * @file    iap_core.c
  * @brief   MC02 单DAP升级核心实现（H723单Bank双槽、状态记录、协议与桥接/接收状态机）。
  */
#include "iap_core.h"
#include <string.h>

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static const uint8_t *flash_ptr(const uint8_t *flash, uint32_t address) {
    if (address < IAP_FLASH_BASE || address >= IAP_FLASH_BASE + IAP_FLASH_SIZE) return NULL;
    return flash + (address - IAP_FLASH_BASE);
}

uint32_t iap_crc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

uint8_t iap_slot_base(uint8_t slot, uint32_t *slot_base, uint32_t *app_base)
{
    if (slot == 0u) { if (slot_base) *slot_base = IAP_SLOT_BASE_A; if (app_base) *app_base = IAP_APP_BASE_A; return 0u; }
    if (slot == 1u) { if (slot_base) *slot_base = IAP_SLOT_BASE_B; if (app_base) *app_base = IAP_APP_BASE_B; return 1u; }
    return 0xFFu;
}

bool iap_payload_valid(const uint8_t *flash, uint32_t app_base, uint32_t size, uint32_t crc32)
{
    if (!flash || size < IAP_APP_MIN || size > IAP_APP_MAX || (size & 3u)) return false;
    const uint8_t *p = flash_ptr(flash, app_base);
    if (!p) return false;
    const uint32_t sp = rd32(p), pc = rd32(p + 4);
    /* H723 RAM_D1 320KiB: 0x24000000..0x2404FFFF；初始SP8字节对齐 */
    if (sp < 0x24000000u || sp > 0x24050000u || (sp & 7u)) return false;
    if (!(pc & 1u) || pc < app_base || pc >= app_base + size) return false;
    return iap_crc32(p, size) == crc32;
}

bool iap_slot_valid(const uint8_t *flash, uint32_t role, uint8_t slot)
{
    uint32_t slot_base, app_base;
    if (iap_slot_base(slot, &slot_base, &app_base) == 0xFFu) return false;
    const uint8_t *h = flash_ptr(flash, slot_base);
    const uint8_t *t = flash_ptr(flash, slot_base + IAP_HEADER_TAIL_OFF);
    if (!h || !t) return false;
    if (rd32(h) != IAP_HEADER_MAGIC || rd32(h + 4) != role || rd32(t) != IAP_HEADER_TAIL_MAGIC) return false;
    const uint32_t size = rd32(h + 12), crc = rd32(h + 16);
    return iap_payload_valid(flash, app_base, size, crc);
}

void iap_make_header(uint8_t header[IAP_HEADER_SIZE], uint32_t role, uint32_t version,
                     uint32_t size, uint32_t crc32)
{
    memset(header, 0xFF, IAP_HEADER_SIZE);
    wr32(header + 0, IAP_HEADER_MAGIC);
    wr32(header + 4, role);
    wr32(header + 8, version);
    wr32(header + 12, size);
    wr32(header + 16, crc32);
    wr32(header + 20, 0u);
    wr32(header + IAP_HEADER_TAIL_OFF, IAP_HEADER_TAIL_MAGIC);
}

void iap_state_encode(const IapState *st, uint8_t rec[IAP_STATE_RECORD_SIZE])
{
    memset(rec, 0, IAP_STATE_RECORD_SIZE);
    wr32(rec + 0, IAP_STATE_MAGIC);
    wr32(rec + 4, st->seq);
    rec[8] = st->active_slot;
    rec[9] = st->confirmed;
    rec[10] = st->attempts;
    rec[11] = 0xFFu;
    wr32(rec + 12, st->version);
    wr32(rec + 16, st->size);
    wr32(rec + 20, st->crc32);
    wr32(rec + 28, iap_crc32(rec, 28u));
}

bool iap_state_decode(const uint8_t rec[IAP_STATE_RECORD_SIZE], IapState *st)
{
    if (!rec || !st) return false;
    if (rd32(rec) != IAP_STATE_MAGIC) return false;
    if (rd32(rec + 28) != iap_crc32(rec, 28u)) return false;
    st->seq = rd32(rec + 4);
    st->active_slot = rec[8];
    st->confirmed = rec[9];
    st->attempts = rec[10];
    st->version = rd32(rec + 12);
    st->size = rd32(rec + 16);
    st->crc32 = rd32(rec + 20);
    if (st->active_slot > 1u && st->active_slot != 0xFFu) return false;
    return true;
}

bool iap_state_find_latest(const uint8_t *state_sector, IapState *out, uint32_t *next_index)
{
    if (!state_sector) return false;
    bool have = false;
    IapState best;
    memset(&best, 0, sizeof best);
    uint32_t next_empty = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < IAP_STATE_MAX_RECORDS; ++i) {
        const uint8_t *rec = state_sector + i * IAP_STATE_RECORD_SIZE;
        bool erased = true;
        for (unsigned j = 0; j < IAP_STATE_RECORD_SIZE; ++j) if (rec[j] != 0xFFu) { erased = false; break; }
        if (erased) {
            if (next_empty == 0xFFFFFFFFu) next_empty = i;
            continue;
        }
        IapState st;
        if (iap_state_decode(rec, &st) && (!have || st.seq > best.seq)) { best = st; have = true; }
    }
    if (out) *out = best;
    if (next_index) *next_index = next_empty;
    return have;
}

bool iap_state_next_record(const uint8_t *state_sector, uint32_t *index, uint32_t *seq)
{
    IapState latest;
    uint32_t next = 0xFFFFFFFFu;
    const bool have = iap_state_find_latest(state_sector, &latest, &next);
    if (next == 0xFFFFFFFFu) return false;
    if (have && latest.seq == 0xFFFFFFFFu) return false;
    if (index) *index = next;
    if (seq) *seq = have ? (latest.seq + 1u) : 1u;
    return true;
}

void iap_boot_plan(const uint8_t *flash, uint32_t role, IapBootPlan *plan)
{
    memset(plan, 0, sizeof *plan);
    plan->slot = 0xFFu;
    const uint8_t *state = flash_ptr(flash, IAP_STATE_BASE);
    if (!state) return;
    IapState st;
    uint32_t next_idx = 0;
    const bool have = iap_state_find_latest(state, &st, &next_idx);
    const bool va = iap_slot_valid(flash, role, 0u);
    const bool vb = iap_slot_valid(flash, role, 1u);
    (void)next_idx;
    if (have) {
        const bool active_ok = st.active_slot == 0u ? va : (st.active_slot == 1u ? vb : false);
        if (active_ok) {
            uint32_t sb, ab;
            iap_slot_base(st.active_slot, &sb, &ab);
            const uint8_t *h = flash_ptr(flash, sb);
            const uint32_t hsize = rd32(h + 12), hcrc = rd32(h + 16);
            if (st.confirmed) {
                plan->boot = true; plan->slot = st.active_slot;
                return;
            }
            if (st.attempts < 3u) {
                plan->write_state = true;
                plan->next_state = st;
                plan->next_state.seq = st.seq + 1u;
                plan->next_state.attempts = (uint8_t)(st.attempts + 1u);
                plan->next_state.size = hsize;
                plan->next_state.crc32 = hcrc;
                plan->boot = true; plan->slot = st.active_slot;
                return;
            }
            const uint8_t other = (uint8_t)(st.active_slot ^ 1u);
            if (iap_slot_valid(flash, role, other)) {
                uint32_t sb2, ab2;
                iap_slot_base(other, &sb2, &ab2);
                const uint8_t *h2 = flash_ptr(flash, sb2);
                plan->write_state = true;
                plan->next_state = st;
                plan->next_state.seq = st.seq + 1u;
                plan->next_state.active_slot = other;
                plan->next_state.confirmed = 1u;
                plan->next_state.attempts = 0u;
                plan->next_state.size = rd32(h2 + 12);
                plan->next_state.crc32 = rd32(h2 + 16);
                plan->boot = true; plan->slot = other; plan->rollback = true;
                return;
            }
            plan->boot = false;
            return;
        }
        /* 记录的活动槽无效：选择另一个有效槽并修正状态 */
        if (va || vb) {
            const uint8_t s = va ? 0u : 1u;
            uint32_t sb, ab;
            iap_slot_base(s, &sb, &ab);
            const uint8_t *h = flash_ptr(flash, sb);
            plan->write_state = true;
            plan->next_state = st;
            plan->next_state.seq = st.seq + 1u;
            plan->next_state.active_slot = s;
            plan->next_state.confirmed = 1u;
            plan->next_state.attempts = 0u;
            plan->next_state.size = rd32(h + 12);
            plan->next_state.crc32 = rd32(h + 16);
            plan->boot = true; plan->slot = s;
        }
        return;
    }
    /* 无有效状态：已有有效槽时按A优先启动并建立已确认状态 */
    if (va || vb) {
        const uint8_t s = va ? 0u : 1u;
        uint32_t sb, ab;
        iap_slot_base(s, &sb, &ab);
        const uint8_t *h = flash_ptr(flash, sb);
        memset(&plan->next_state, 0, sizeof plan->next_state);
        plan->next_state.seq = 1u;
        plan->next_state.active_slot = s;
        plan->next_state.confirmed = 1u;
        plan->next_state.attempts = 0u;
        plan->next_state.size = rd32(h + 12);
        plan->next_state.crc32 = rd32(h + 16);
        plan->write_state = true;
        plan->boot = true;
        plan->slot = s;
    }
}

bool iap_confirm_active(const uint8_t *flash, bool (*write_state)(void *ctx, const IapState *st), void *ctx)
{
    if (!flash || !write_state) return false;
    const uint8_t *state = flash_ptr(flash, IAP_STATE_BASE);
    if (!state) return false;
    IapState st;
    uint32_t next_idx = 0;
    const bool have = iap_state_find_latest(state, &st, &next_idx);
    if (!have || st.active_slot > 1u) return false;
    uint32_t sb, ab;
    iap_slot_base(st.active_slot, &sb, &ab);
    if (!iap_slot_valid(flash, IAP_ROLE_BOARD1, st.active_slot)) return false;
    if (st.confirmed) return true;
    IapState next = st;
    next.seq = st.seq + 1u;
    next.confirmed = 1u;
    next.attempts = 0u;
    return write_state(ctx, &next);
}

static void encode_pairs(const uint8_t *in, uint32_t n, uint8_t *out)
{
    for (uint32_t i = 0; i < n; ++i) {
        out[2 * i] = (uint8_t)(0x80u | (in[i] >> 4));
        out[2 * i + 1] = (uint8_t)(0x90u | (in[i] & 0x0Fu));
    }
}

bool iap_decode_pairs(uint8_t *p, uint32_t count)
{
    if (!p) return false;
    for (uint32_t i = 0; i < count; ++i) {
        const uint8_t hi = p[2 * i], lo = p[2 * i + 1];
        if ((hi & 0xF0u) != 0x80u || (lo & 0xF0u) != 0x90u) return false;
        p[i] = (uint8_t)((hi << 4) | (lo & 0x0Fu));
    }
    return true;
}

size_t iap_wire_build(uint8_t *wire, size_t cap, uint8_t op, uint32_t arg, uint32_t value,
                      const uint8_t *data, uint32_t words)
{
    if (!wire || words > 64u) return 0;
    const uint32_t nbytes = words * 4u;
    if (nbytes && !data) return 0;
    uint8_t body[12 + 256];
    body[0] = op; body[1] = (uint8_t)words;
    wr32(body + 2, arg); wr32(body + 6, value);
    if (nbytes) memcpy(body + 10, data, nbytes);
    const uint32_t body_len = 10u + nbytes;
    const uint32_t raw_len = body_len + 4u;
    if (cap < 2u + 2u * raw_len) return 0;
    uint8_t raw[12 + 256 + 4];
    memcpy(raw, body, body_len);
    wr32(raw + body_len, iap_crc32(body, body_len));
    wire[0] = 0xE7u; wire[1] = 0xB1u;
    encode_pairs(raw, raw_len, wire + 2);
    return 2u + 2u * raw_len;
}

bool iap_raw_decode(uint8_t *raw, size_t raw_len, IapPacket *out)
{
    if (!raw || !out || raw_len < 14u) return false;
    const uint8_t words = raw[1];
    if (words > 64u) return false;
    if (raw_len != 14u + 4u * (size_t)words) return false;
    const uint32_t body_len = 10u + 4u * (uint32_t)words;
    if (rd32(raw + body_len) != iap_crc32(raw, body_len)) return false;
    const uint8_t op = raw[0];
    if (op < IAP_OP_HELLO || op > IAP_OP_FINISH) return false;
    out->op = op;
    out->words = words;
    out->arg = rd32(raw + 2);
    out->value = rd32(raw + 6);
    if (words) memcpy(out->data, raw + 10, 4u * words);
    return true;
}

bool iap_wire_decode(const uint8_t *wire, size_t len, IapPacket *out)
{
    if (!wire || !out || len < 2u + 2u * 14u || (len & 1u)) return false;
    if (wire[0] != 0xE7u || wire[1] != 0xB1u) return false;
    const uint32_t raw_len = (uint32_t)((len - 2u) / 2u);
    if (raw_len > 14u + 256u) return false;
    uint8_t buf[2u * (14u + 256u)];
    memcpy(buf, wire + 2, 2u * raw_len);
    if (!iap_decode_pairs(buf, raw_len)) return false;
    return iap_raw_decode(buf, raw_len, out);
}

size_t iap_response_build(const IapPacket *req, uint32_t status, uint8_t out[16])
{
    if (!req || !out) return 0;
    out[0] = 0xE7u; out[1] = 0xB1u;
    out[2] = (uint8_t)(req->op | 0x80u); out[3] = 0u;
    wr32(out + 4, req->arg);
    wr32(out + 8, status);
    wr32(out + 12, iap_crc32(out, 12u));
    return 16u;
}

uint16_t iap_can_req_id(uint8_t op) { return (uint16_t)(IAP_CAN_REQ_BASE + op); }
uint16_t iap_can_ack_id(uint8_t op) { return (uint16_t)(IAP_CAN_ACK_BASE + op); }
void iap_can_encode(uint32_t arg, uint32_t value, uint8_t out[8]) { wr32(out, arg); wr32(out + 4, value); }
void iap_can_decode(const uint8_t in[8], uint32_t *arg, uint32_t *value)
{
    if (arg) *arg = rd32(in);
    if (value) *value = rd32(in + 4);
}

uint32_t iap_bridge_forward(const IapPacket *req, IapExchangeFn exchange, void *ctx)
{
    if (!req || !exchange) return IAP_BAD_PACKET;
    if (req->op == IAP_OP_DATA) {
        if (!req->words || req->value != 0u || (req->arg & 3u) ||
            req->arg > IAP_APP_MAX - 4u * (uint32_t)req->words) return IAP_BAD_PACKET;
        for (uint32_t i = 0; i < 4u * req->words; i += 4u) {
            const uint32_t status = exchange(ctx, IAP_OP_DATA, req->arg + i, rd32(req->data + i));
            if ((status & IAP_STATUS_MASK) != IAP_OK) return status;
        }
        return IAP_OK;
    }
    if (req->words || (req->op != IAP_OP_HELLO && req->op != IAP_OP_BEGIN && req->op != IAP_OP_FINISH))
        return IAP_BAD_PACKET;
    return exchange(ctx, req->op, req->arg, req->value);
}

static bool select_target_slot(const uint8_t *flash, uint8_t *slot)
{
    const uint8_t *state = flash_ptr(flash, IAP_STATE_BASE);
    IapState st;
    uint32_t next = 0;
    const bool have = state && iap_state_find_latest(state, &st, &next);
    if (have && st.active_slot <= 1u && iap_slot_valid(flash, IAP_ROLE_BOARD1, st.active_slot)) {
        *slot = (uint8_t)(st.active_slot ^ 1u);
        return true;
    }
    if (!iap_slot_valid(flash, IAP_ROLE_BOARD1, 0u)) { *slot = 0u; return true; }
    if (!iap_slot_valid(flash, IAP_ROLE_BOARD1, 1u)) { *slot = 1u; return true; }
    *slot = 0u;
    return true;
}

void iap_update_init(IapUpdate *u, const uint8_t *flash, const IapFlashOps *ops)
{
    memset(u, 0, sizeof *u);
    u->flash = flash;
    if (ops) u->ops = *ops;
    u->state = IAP_ST_IDLE;
    u->target_slot = 0xFFu;
}

static bool write_state_record(IapUpdate *u, IapState *st)
{
    if (!u->flash || !u->ops.write_state) return false;
    const uint8_t *state = flash_ptr(u->flash, IAP_STATE_BASE);
    uint32_t idx, seq;
    if (!state || !iap_state_next_record(state, &idx, &seq)) return false;
    st->seq = seq;
    return u->ops.write_state(u->ops.ctx, st);
}

uint32_t iap_update_command(IapUpdate *u, uint8_t op, uint32_t arg, uint32_t value)
{
    if (!u) return IAP_BAD_STATE;
    u->reset_after = false;
    if (op == IAP_OP_HELLO) {
        if (arg != IAP_ROLE_BOARD1 || value != 0u) return IAP_BAD_PACKET;
        uint8_t target = 0;
        (void)select_target_slot(u->flash, &target);
        u->target_slot = target;
        u->state = IAP_ST_CONNECTED;
        return (uint32_t)IAP_OK | ((uint32_t)target << IAP_STATUS_SLOT_SHIFT);
    }
    if (op == IAP_OP_BEGIN) {
        if (arg < IAP_APP_MIN || arg > IAP_APP_MAX || (arg & 3u)) return IAP_BAD_SIZE;
        if (u->state == IAP_ST_RECEIVING) {
            if (u->next == 0u && arg == u->length && value == u->crc)
                return (uint32_t)IAP_OK | ((uint32_t)u->target_slot << IAP_STATUS_SLOT_SHIFT);
            return IAP_BAD_STATE;
        }
        if (u->state != IAP_ST_CONNECTED) return IAP_BAD_STATE;
        uint8_t target = 0;
        select_target_slot(u->flash, &target);
        u->target_slot = target;
        uint32_t sb, ab;
        iap_slot_base(target, &sb, &ab);
        const uint8_t *h = flash_ptr(u->flash, sb);
        if (h && iap_slot_valid(u->flash, IAP_ROLE_BOARD1, target) &&
            rd32(h + 12) == arg && rd32(h + 16) == value)
            return (uint32_t)IAP_CURRENT | ((uint32_t)target << IAP_STATUS_SLOT_SHIFT);
        if (!u->ops.erase_slot || !u->ops.erase_slot(u->ops.ctx, target)) return IAP_WRITE_ERROR;
        u->length = arg; u->crc = value; u->next = 0u;
        memset(u->buffer, 0xFF, sizeof u->buffer);
        u->state = IAP_ST_RECEIVING;
        return (uint32_t)IAP_OK | ((uint32_t)target << IAP_STATUS_SLOT_SHIFT);
    }
    if (u->state != IAP_ST_RECEIVING) return IAP_BAD_STATE;
    uint32_t sb, ab;
    iap_slot_base(u->target_slot, &sb, &ab);
    if (op == IAP_OP_DATA) {
        if ((arg & 3u) || arg >= u->length || arg > u->next) return IAP_ORDER;
        if (arg < u->next) {
            const uint8_t *p = flash_ptr(u->flash, ab + arg);
            return (p && rd32(p) == value) ? IAP_OK : IAP_ORDER;
        }
        wr32(u->buffer + (arg & 31u), value);
        u->next += 4u;
        if ((u->next & 31u) == 0u) {
            if (!u->ops.program32 || !u->ops.program32(u->ops.ctx, ab + u->next - 32u, u->buffer))
                return IAP_WRITE_ERROR;
        }
        return IAP_OK;
    }
    if (op != IAP_OP_FINISH) return IAP_BAD_PACKET;
    if (u->next != u->length || arg != u->length || value != u->crc) return IAP_ORDER;
    if ((u->length & 31u) != 0u) {
        for (uint32_t i = (u->length & 31u); i < 32u; ++i) u->buffer[i] = 0xFFu;
        if (!u->ops.program32 || !u->ops.program32(u->ops.ctx, ab + (u->length & ~31u), u->buffer))
            return IAP_WRITE_ERROR;
    }
    if (!iap_payload_valid(u->flash, ab, u->length, u->crc)) return IAP_BAD_IMAGE;
    uint8_t header[IAP_HEADER_SIZE];
    iap_make_header(header, IAP_ROLE_BOARD1, 0u, u->length, u->crc);
    if (!u->ops.program32 || !u->ops.program32(u->ops.ctx, sb, header) ||
        !u->ops.program32(u->ops.ctx, sb + IAP_HEADER_TAIL_OFF, header + IAP_HEADER_TAIL_OFF))
        return IAP_WRITE_ERROR;
    if (!iap_slot_valid(u->flash, IAP_ROLE_BOARD1, u->target_slot)) return IAP_WRITE_ERROR;
    IapState st;
    memset(&st, 0, sizeof st);
    st.active_slot = u->target_slot;
    st.confirmed = 0u;
    st.attempts = 0u;
    st.version = 0u;
    st.size = u->length;
    st.crc32 = u->crc;
    if (!write_state_record(u, &st)) return IAP_WRITE_ERROR;
    u->state = IAP_ST_COMPLETE;
    u->reset_after = true;
    return (uint32_t)IAP_OK | ((uint32_t)u->target_slot << IAP_STATUS_SLOT_SHIFT);
}
