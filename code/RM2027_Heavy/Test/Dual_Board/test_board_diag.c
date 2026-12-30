#include "Board_Diagnostics.h"
#include "Board_Config.h"
#include "CanMonitor.h"
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "Uart1_Buffer.h"
#include "../Host_Trace/HostTrace.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static char logBuf[8192];
static unsigned printCount;
static uint32_t dropCount;
static uint64_t nowUs = 5000000ULL;
static CanMonitorStats fakeMon;
static TwoBoardServiceDiag fakeSvc;
static Mc02CanBusDiag fakeDiag;

void Uart1Buffer_Printf(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt);
    char line[1024];
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    const size_t used = strlen(logBuf);
    if (used + strlen(line) + 1U < sizeof logBuf) strcpy(logBuf + used, line);
    printCount++;
}
uint32_t Uart1Buffer_DropCount(void) { return dropCount; }
uint64_t Mc02Can_TimeUs64(void) { return nowUs; }
bool Mc02Can_GetBusDiag(uint8_t bus, Mc02CanBusDiag *out)
{
    (void)bus;
    HOST_ASSERT(out != NULL);
    *out = fakeDiag;
    return true;
}
void TwoBoardService_GetDiag(TwoBoardServiceDiag *out) { HOST_ASSERT(out); *out = fakeSvc; }
const CanMonitorStats *CanMonitor_Get(void) { return &fakeMon; }

int main(void)
{
    Link l; memset(&l, 0, sizeof l);
    l.role = BOARD1; l.peer_online = true; l.echo_ok = true; l.session_valid = true;
    l.rx_last_seq = 42; l.tx_last_seq = 41; l.rx_flags = 0x01; l.rx_fault = 0; l.rx_echo = 41;
    l.rx_frames = 100; l.rx_duplicates = 2; l.rx_bad = 1; l.rx_stale = 3; l.rx_timeouts = 1; l.tx_frames = 90;
    l.last_rx_us = 4995000; l.last_echo_ok_us = 4990000;
    memset(&fakeSvc, 0, sizeof fakeSvc);
    fakeSvc.submit = 90; fakeSvc.tx_complete = 88; fakeSvc.tx_error = 1; fakeSvc.tx_timeout = 1; fakeSvc.submit_fail = 2; fakeSvc.nonlink_rx = 4;
    memset(&fakeDiag, 0, sizeof fakeDiag);
    fakeDiag.rx_queue_drops = 5; fakeDiag.rx_fifo_lost = 6; fakeDiag.bus_off = 1; fakeDiag.bus_offs = 7;
    fakeDiag.error_passive_active = 1; fakeDiag.error_passive = 8; fakeDiag.error_warning_active = 1; fakeDiag.error_warnings = 9;
    dropCount = 11;
    memset(&fakeMon, 0, sizeof fakeMon); fakeMon.role = BOARD1;
    fakeMon.bus[0].consumed = 50; fakeMon.bus[0].feedback = 48; fakeMon.bus[0].other = 2;
    fakeMon.bus[0].id_counts[0] = 12; fakeMon.bus[0].id_counts[1] = 13; fakeMon.bus[0].id_mask = 0x03;
    fakeMon.bus[0].last_id = 0x201; fakeMon.bus[0].last_rx_us = 4999000; fakeMon.bus[0].last_age_us = 1500; fakeMon.bus[0].max_age_us = 2500;
    fakeMon.bus[1].consumed = 20; fakeMon.bus[1].feedback = 20; fakeMon.bus[1].damiao_counts[1] = 20; fakeMon.bus[1].damiao_mask = 0x02; fakeMon.bus[1].last_dev = 1; fakeMon.bus[1].last_id = 0x000;
    fakeDiag.rx_rejected = 3; fakeDiag.last_rejected_id = 0x208; fakeDiag.last_rejected_dlc = 8; fakeDiag.last_rejected_verdict = MC02_CAN_REJECT_ID; fakeDiag.last_rejected_us = 4800000; fakeDiag.rx_frames = 100; fakeDiag.rx_accepted = 95;
    logBuf[0] = '\0';
    HOST_STEP("板1链路与CAN1/2监测诊断字段");
    BoardDiagnostics_ReportLink(&l);
    HOST_ASSERT(strstr(logBuf, "B1LINK,peer_online=1") != NULL);
    HOST_ASSERT(strstr(logBuf, "echo_ok=1") != NULL && strstr(logBuf, "session_valid=1") != NULL);
    HOST_ASSERT(strstr(logBuf, "rx_age_ms=5") != NULL && strstr(logBuf, "echo_age_ms=10") != NULL);
    HOST_ASSERT(strstr(logBuf, "tx_complete=88") != NULL && strstr(logBuf, "tx_failed=1") != NULL && strstr(logBuf, "tx_timeout=1") != NULL);
    HOST_ASSERT(strstr(logBuf, "nonlink=4") != NULL && strstr(logBuf, "qdrop=5") != NULL && strstr(logBuf, "bus_off=1") != NULL && strstr(logBuf, "uart_drop=11") != NULL);
    HOST_ASSERT(strstr(logBuf, "CANMON,role=1,bus=1") != NULL && strstr(logBuf, "ids=0x201:12,0x202:13") != NULL);
    HOST_ASSERT(strstr(logBuf, "last_rej_id=0x208") != NULL && strstr(logBuf, "last_rej=ID") != NULL);
    HOST_ASSERT(strstr(logBuf, "CANMON,role=1,bus=2") != NULL && strstr(logBuf, "damiao=1:20") != NULL);
    logBuf[0] = '\0';
    HOST_STEP("板2报告在线/故障与准备位清零");
    memset(&l, 0, sizeof l); l.role = BOARD2; l.peer_online = true; l.echo_ok = true; l.session_valid = true;
    l.rx_last_seq = 7; l.tx_last_seq = 8; l.rx_flags = 0x01; l.local_flags = ST_ONLINE; l.local_fault = 0; l.local_mode = 0;
    l.rx_frames = 10; l.tx_frames = 9; l.last_rx_us = 4998000; l.last_echo_ok_us = 4997000;
    fakeMon.role = BOARD2; memset(fakeMon.bus, 0, sizeof fakeMon.bus);
    BoardDiagnostics_ReportLink(&l);
    HOST_ASSERT(strstr(logBuf, "B2LINK,peer_online=1") != NULL && strstr(logBuf, "local_flags=0x01") != NULL && strstr(logBuf, "local_fault=0") != NULL);
    HOST_ASSERT(strstr(logBuf, "echo_ok=1") != NULL && strstr(logBuf, "session_valid=1") != NULL);
    puts("ok board diagnostics");
    return 0;
}
