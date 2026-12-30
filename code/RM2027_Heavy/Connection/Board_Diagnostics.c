/**
  * @file    Board_Diagnostics.c
  * @brief   B1LINK/B2LINK 双向链路诊断与 CAN1/CAN2 被动反馈监测输出。
  */
#include "Board_Diagnostics.h"
#include "Board_Config.h"
#include "CanMonitor.h"
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "Uart1_Buffer.h"
#include <stdio.h>
#include <string.h>

/** @brief 提示板角色和本板设备总线分配，启动时调用一次。 */
void BoardDiagnostics_ReportStartup(uint8_t role)
{
  if (role == BOARD1)
  {
    Uart1Buffer_Printf("\r\nMC02 BOARD1 READY: CAN1 wheels, CAN2 Damiao, CAN3 link (link-only TX block)\r\n");
  }
  else
  {
    Uart1Buffer_Printf("\r\nMC02 BOARD2 READY: CAN1 friction, CAN2 upper, CAN3 link (link-only TX block)\r\n");
  }
}

static const char *verdictName(uint8_t v)
{
  switch (v)
  {
  case MC02_CAN_OK: return "OK";
  case MC02_CAN_REJECT_FRAME_TYPE: return "FRAME_TYPE";
  case MC02_CAN_REJECT_ID: return "ID";
  case MC02_CAN_REJECT_DLC: return "DLC";
  case MC02_CAN_REJECT_PAYLOAD: return "PAYLOAD";
  default: return "?";
  }
}

static long ageMs(uint32_t now, uint32_t stamp, bool valid)
{
  if (!valid) return -1;
  uint32_t age = now - stamp;
  if (age > 0x7fffffffu) return -1;
  return (long)(age / 1000u);
}

static void formatIdCounts(const CanMonBusStats *st, char *out, size_t cap)
{
  size_t used = 0u;
  out[0] = '\0';
  for (unsigned i = 0u; i < CANMON_ID_COUNT; ++i)
  {
    if (st->id_counts[i] == 0u) continue;
    int n = snprintf(out + used, cap - used, "%s0x%03X:%lu", used ? "," : "",
                     (unsigned)(0x201u + i), (unsigned long)st->id_counts[i]);
    if (n < 0 || (size_t)n >= cap - used) break;
    used += (size_t)n;
  }
  if (used == 0u) snprintf(out, cap, "-");
}

static void formatDamiaoCounts(const CanMonBusStats *st, char *out, size_t cap)
{
  size_t used = 0u;
  out[0] = '\0';
  for (unsigned d = 1u; d < CANMON_DAMIAO_COUNT; ++d)
  {
    if (st->damiao_counts[d] == 0u) continue;
    int n = snprintf(out + used, cap - used, "%s%d:%lu", used ? "," : "",
                     (int)d, (unsigned long)st->damiao_counts[d]);
    if (n < 0 || (size_t)n >= cap - used) break;
    used += (size_t)n;
  }
  if (used == 0u) snprintf(out, cap, "-");
}

static void reportBusMonitor(uint8_t role, uint8_t bus, uint32_t now,
                             const CanMonBusStats *st)
{
  Mc02CanBusDiag d;
  memset(&d, 0, sizeof d);
  (void)Mc02Can_GetBusDiag(bus, &d);
  char ids[256], devs[128];
  formatIdCounts(st, ids, sizeof ids);
  formatDamiaoCounts(st, devs, sizeof devs);
  const long fb_age = (st->feedback && st->last_rx_us) ? ageMs(now, st->last_rx_us, true) : -1;
  const long rej_age = (d.rx_rejected && d.last_rejected_us) ?
                       ageMs(now, (uint32_t)d.last_rejected_us, true) : -1;
  Uart1Buffer_Printf("CANMON,role=%u,bus=%u,consumed=%lu,fb=%lu,other=%lu,id_mask=0x%02X,ids=%s,"
      "damiao_mask=0x%02X,damiao=%s,last_id=0x%03X,last_dev=%u,fb_age_ms=%ld,"
      "last_age_ms=%lu,max_age_ms=%lu,rx_frames=%lu,rx_accepted=%lu,rx_rejected=%lu,"
      "last_rej_id=0x%03X,last_rej_dlc=%u,last_rej=%s,rej_age_ms=%ld,"
      "qdrop=%lu,fifo_lost=%lu,queue_peak=%lu,bus_offs=%lu,bo=%u,ep=%u,ep_cnt=%lu,ew=%u,ew_cnt=%lu\r\n",
      (unsigned)role, (unsigned)bus,
      (unsigned long)st->consumed, (unsigned long)st->feedback, (unsigned long)st->other,
      (unsigned)st->id_mask, ids, (unsigned)st->damiao_mask, devs,
      (unsigned)st->last_id, (unsigned)st->last_dev, fb_age,
      (unsigned long)(st->last_age_us / 1000u), (unsigned long)(st->max_age_us / 1000u),
      (unsigned long)d.rx_frames, (unsigned long)d.rx_accepted, (unsigned long)d.rx_rejected,
      (unsigned)d.last_rejected_id, (unsigned)d.last_rejected_dlc,
      verdictName(d.last_rejected_verdict), rej_age,
      (unsigned long)d.rx_queue_drops, (unsigned long)d.rx_fifo_lost,
      (unsigned long)d.rx_queue_peak, (unsigned long)d.bus_offs,
      (unsigned)d.bus_off, (unsigned)d.error_passive_active, (unsigned long)d.error_passive,
      (unsigned)d.error_warning_active, (unsigned long)d.error_warnings);
}

void BoardDiagnostics_ReportLink(const Link *link)
{
  if (!link) return;
  const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
  TwoBoardServiceDiag svc;
  TwoBoardService_GetDiag(&svc);
  Mc02CanBusDiag can3;
  memset(&can3, 0, sizeof can3);
  (void)Mc02Can_GetBusDiag(MC02_CAN_BUS3, &can3);
  const long rx_age = ageMs(now, link->last_rx_us, link->peer_online);
  const long echo_age = ageMs(now, link->last_echo_ok_us, link->echo_ok);
  const unsigned long uart_drop = (unsigned long)Uart1Buffer_DropCount();
  const char *prefix = link->role == BOARD1 ? "B1LINK" : "B2LINK";
  if (link->role == BOARD1)
  {
    Uart1Buffer_Printf("%s,peer_online=%u,flags=0x%02X,fault=%u,echo=%u,rx=%lu,dup=%lu,bad=%lu,stale=%lu,to=%lu,tx=%lu,"
        "echo_ok=%u,session_valid=%u,rx_seq=%u,tx_seq=%u,rx_age_ms=%ld,echo_age_ms=%ld,"
        "tx_submit=%lu,tx_complete=%lu,tx_failed=%lu,tx_timeout=%lu,tx_submit_fail=%lu,nonlink=%lu,"
        "qdrop=%lu,fifo_lost=%lu,qpeak=%lu,bus_off=%u,bus_offs=%lu,ep=%u,ep_cnt=%lu,ew=%u,ew_cnt=%lu,uart_drop=%lu\r\n",
        prefix, (unsigned)link->peer_online, (unsigned)link->rx_flags, (unsigned)link->rx_fault,
        (unsigned)link->rx_echo, (unsigned long)link->rx_frames, (unsigned long)link->rx_duplicates,
        (unsigned long)link->rx_bad, (unsigned long)link->rx_stale, (unsigned long)link->rx_timeouts,
        (unsigned long)link->tx_frames, (unsigned)link->echo_ok, (unsigned)link->session_valid,
        (unsigned)link->rx_last_seq, (unsigned)link->tx_last_seq, rx_age, echo_age,
        (unsigned long)svc.submit, (unsigned long)svc.tx_complete, (unsigned long)svc.tx_error,
        (unsigned long)svc.tx_timeout, (unsigned long)svc.submit_fail, (unsigned long)svc.nonlink_rx,
        (unsigned long)can3.rx_queue_drops, (unsigned long)can3.rx_fifo_lost,
        (unsigned long)can3.rx_queue_peak, (unsigned)can3.bus_off, (unsigned long)can3.bus_offs,
        (unsigned)can3.error_passive_active, (unsigned long)can3.error_passive,
        (unsigned)can3.error_warning_active, (unsigned long)can3.error_warnings, uart_drop);
  }
  else
  {
    Uart1Buffer_Printf("%s,peer_online=%u,reqSeq=%u,reqFlags=0x%02X,reqFault=%u,rx=%lu,dup=%lu,bad=%lu,stale=%lu,to=%lu,tx=%lu,"
        "echo_ok=%u,session_valid=%u,rx_seq=%u,tx_seq=%u,rx_age_ms=%ld,echo_age_ms=%ld,"
        "local_flags=0x%02X,local_fault=%u,tx_submit=%lu,tx_complete=%lu,tx_failed=%lu,tx_timeout=%lu,tx_submit_fail=%lu,nonlink=%lu,"
        "qdrop=%lu,fifo_lost=%lu,qpeak=%lu,bus_off=%u,bus_offs=%lu,ep=%u,ep_cnt=%lu,ew=%u,ew_cnt=%lu,uart_drop=%lu\r\n",
        prefix, (unsigned)link->peer_online, (unsigned)link->rx_last_seq, (unsigned)link->rx_flags,
        (unsigned)link->rx_fault, (unsigned long)link->rx_frames, (unsigned long)link->rx_duplicates,
        (unsigned long)link->rx_bad, (unsigned long)link->rx_stale, (unsigned long)link->rx_timeouts,
        (unsigned long)link->tx_frames, (unsigned)link->echo_ok, (unsigned)link->session_valid,
        (unsigned)link->rx_last_seq, (unsigned)link->tx_last_seq, rx_age, echo_age,
        (unsigned)link->local_flags, (unsigned)link->local_fault,
        (unsigned long)svc.submit, (unsigned long)svc.tx_complete, (unsigned long)svc.tx_error,
        (unsigned long)svc.tx_timeout, (unsigned long)svc.submit_fail, (unsigned long)svc.nonlink_rx,
        (unsigned long)can3.rx_queue_drops, (unsigned long)can3.rx_fifo_lost,
        (unsigned long)can3.rx_queue_peak, (unsigned)can3.bus_off, (unsigned long)can3.bus_offs,
        (unsigned)can3.error_passive_active, (unsigned long)can3.error_passive,
        (unsigned)can3.error_warning_active, (unsigned long)can3.error_warnings, uart_drop);
  }

  const CanMonitorStats *mon = CanMonitor_Get();
  if (mon->role == link->role)
  {
    reportBusMonitor(link->role, MC02_CAN_BUS1, now, &mon->bus[0]);
    reportBusMonitor(link->role, MC02_CAN_BUS2, now, &mon->bus[1]);
  }
}
