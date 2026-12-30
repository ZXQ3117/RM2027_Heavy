#include "b1d_logic.h"
#include <stdio.h>
static int fails=0;
#define CHECK(c) do{if(!(c)){printf("FAIL %d %s\n",__LINE__,#c);fails++;}}while(0)
int main(void){
    B1dQuery q; b1d_q_init(&q);
    uint32_t t=1000000u;
    CHECK(b1d_q_begin_tx(&q,2,8,false,t));
    CHECK(!b1d_q_begin_tx(&q,3,8,false,t)); /* 在途禁止重入 */
    /* 发送未完成前旧帧/提前帧不匹配 */
    CHECK(b1d_q_read_reply(&q,2,8,t-1,t)==B1D_RX_LATE);
    CHECK(q.waiting==false && q.rd_match==0);
    b1d_q_tx_done(&q,true,t);
    CHECK(q.waiting && q.tx_ok==1);
    /* 提交前时标旧帧拒绝 */
    CHECK(b1d_q_read_reply(&q,2,8,t-1,t)==B1D_RX_LATE && q.waiting);
    /* 错ID/寄存器错配 */
    CHECK(b1d_q_read_reply(&q,3,8,t+10,t)==B1D_RX_MISMATCH && q.waiting);
    CHECK(b1d_q_read_reply(&q,2,9,t+10,t)==B1D_RX_MISMATCH && q.waiting);
    /* 正确回复匹配 */
    CHECK(b1d_q_read_reply(&q,2,8,t+20,t)==B1D_RX_READ_MATCH && !q.waiting);
    CHECK(q.rd_match==1);
    /* 匹配后重复应答不重复生效 */
    CHECK(b1d_q_read_reply(&q,2,8,t+30,t)==B1D_RX_MISMATCH);
    CHECK(q.rd_match==1);
    /* 超时边界：29.999ms不超时，30ms超时 */
    t+=1000u;
    CHECK(b1d_q_begin_tx(&q,2,14,false,t)); b1d_q_tx_done(&q,true,t);
    CHECK(!b1d_q_timeout(&q,t+B1D_QUERY_TIMEOUT_US-1u));
    CHECK(b1d_q_timeout(&q,t+B1D_QUERY_TIMEOUT_US) && q.timeouts==1 && !q.waiting);
    /* 超时后的迟到同号应答不生效 */
    CHECK(b1d_q_read_reply(&q,2,14,t+B1D_QUERY_TIMEOUT_US+1u,t+B1D_QUERY_TIMEOUT_US+1u)==B1D_RX_MISMATCH);
    CHECK(q.rd_match==1);
    /* 发送失败：不进入等待 */
    t+=100000u; CHECK(b1d_q_begin_tx(&q,5,0,true,t)); b1d_q_tx_done(&q,false,t);
    CHECK(!q.waiting && q.tx_fail==1);
    /* 状态查询：提交前被动帧不充当应答；提交后同设备才匹配 */
    t+=100000u; CHECK(b1d_q_begin_tx(&q,5,0,true,t));
    CHECK(b1d_q_status_frame(&q,5,t-1,t)==B1D_RX_IGNORE); /* 发送未完成 */
    b1d_q_tx_done(&q,true,t);
    CHECK(b1d_q_status_frame(&q,5,t-1,t)==B1D_RX_LATE && q.waiting);
    CHECK(b1d_q_status_frame(&q,4,t+5,t)==B1D_RX_IGNORE && q.waiting);
    CHECK(b1d_q_status_frame(&q,5,t+10,t)==B1D_RX_STATUS_MATCH && !q.waiting && q.qstatus_match==1);
    /* 每轮窗口跟踪：窗口增量、连续零帧轮次、过期轮次、窗口最大间隔 */
    B1dRoundTrack tr; b1d_track_init(&tr, 100u);
    b1d_track_round(&tr, 110u, true, 5000u);
    CHECK(tr.window_frames==10u && tr.consecutive_zero==0u && tr.stale_rounds==0u && tr.max_gap_us==5000u);
    b1d_track_round(&tr, 110u, false, 200000u);
    CHECK(tr.window_frames==0u && tr.consecutive_zero==1u && tr.stale_rounds==1u && tr.max_gap_us==200000u);
    b1d_track_round(&tr, 110u, false, 300000u);
    CHECK(tr.consecutive_zero==2u && tr.stale_rounds==2u && tr.max_gap_us==300000u);
    b1d_track_round(&tr, 115u, true, 1000u);
    CHECK(tr.window_frames==5u && tr.consecutive_zero==0u && tr.stale_rounds==2u && tr.max_gap_us==300000u);
    if(fails){printf("FAILED %d\n",fails);return 1;}
    printf("ok board1 diag logic\n"); return 0;
}
