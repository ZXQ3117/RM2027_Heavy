/**
  * @file    Two_Board_Service.c
  * @brief   CAN3 发送事务、接收队列与板间状态机的轮询服务。
  */
#include "Two_Board_Service.h"
#include "Mc02CanBus.h"
#include <string.h>

static Mc02CanTxRequest linkRequest;
static bool linkPending;
static uint8_t pendingSequence;
static uint32_t pendingSinceUs;
static TwoBoardServiceDiag diag;
static TwoBoardIapRxFn iap_rx_handler;

void TwoBoardService_Init(void)
{
    memset(&linkRequest, 0, sizeof linkRequest);
    linkPending = false;
    pendingSequence = 0U;
    pendingSinceUs = 0U;
    memset(&diag, 0, sizeof diag);
    iap_rx_handler = NULL;
}

void TwoBoardService_SetIapRxHandler(TwoBoardIapRxFn fn)
{
    iap_rx_handler = fn;
}

int TwoBoardService_Poll(Link *link, uint32_t nowUs)
{
    int newFrames = 0;
    Mc02Can_Poll();
    Mc02Can_TxPoll();

    if (linkPending && !linkRequest.Pending) {
        linkPending = false;
        if ((linkRequest.Flags & FDCAN_TX_EVENT) != 0U) {
            diag.tx_complete++;
            link_commit_tx(link, pendingSequence, nowUs);
        } else {
            diag.tx_error++;
            link_abort_tx(link);
        }
        pendingSequence = 0U;
        diag.pending = false;
        diag.pending_seq = 0U;
    }

    if (linkPending && (uint32_t)(nowUs - pendingSinceUs) > LINK_PERIOD_US) {
        Mc02Can_Abort(&linkRequest);
        linkPending = false;
        diag.tx_timeout++;
        link_abort_tx(link);
        pendingSequence = 0U;
        diag.pending = false;
        diag.pending_seq = 0U;
    }

    Mc02CanFrame frame;
    while (Mc02Can_TakeRxBus(MC02_CAN_BUS3, &frame)) {
        if (frame.id == LINK_ID_B1_TO_B2 || frame.id == LINK_ID_B2_TO_B1) {
            uint32_t receivedUs = (uint32_t)frame.rx_us;
            if ((int32_t)(receivedUs - nowUs) > 0) receivedUs = nowUs;
            if (link_rx(link, frame.id, frame.data, frame.dlc, receivedUs, nowUs) == 1) newFrames++;
        } else if (iap_rx_handler != NULL) {
            iap_rx_handler(frame.id, frame.data);
        } else {
            diag.nonlink_rx++;
        }
    }

    link_tick(link, nowUs);
    uint16_t id;
    uint8_t data[8];
    if (!linkPending && link_poll_tx(link, nowUs, &id, data)) {
        if (Mc02Can_SendRequest(MC02_CAN_BUS3, id, LINK_DLC, data, &linkRequest) == HAL_OK) {
            linkPending = true;
            pendingSequence = data[2];
            pendingSinceUs = nowUs;
            diag.submit++;
            diag.pending = true;
            diag.pending_seq = pendingSequence;
        } else {
            diag.submit_fail++;
            link_abort_tx(link);
        }
    }
    Mc02Can_TxPoll();
    return newFrames;
}

void TwoBoardService_ReadCounters(uint32_t out[5])
{
    if (!out) return;
    out[0] = diag.submit;
    out[1] = diag.submit_fail;
    out[2] = diag.tx_complete;
    out[3] = diag.tx_error + diag.tx_timeout;
    out[4] = diag.nonlink_rx;
}

void TwoBoardService_GetDiag(TwoBoardServiceDiag *out)
{
    if (out) *out = diag;
}
