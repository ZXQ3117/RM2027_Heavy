#include "gantry_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int fails=0;
#define CHECK(c) do{ if(!(c)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#c); fails++;} }while(0)
static uint32_t now; static int16_t ang[3]; static uint32_t hb=1;
static void feed3(GantryCore *g){ for(unsigned i=0;i<3;++i) gc_feedback(g,(uint8_t)i,(uint16_t)ang[i],0,0,25,now,now); }
static void init_cal(GantryCore *g,float sig){
    gc_init(g); ang[0]=1000;ang[1]=1000;ang[2]=1000; now=100000; feed3(g);
    int32_t sg[3]={-1,-1,-1}, zc[3]={0,0,0};
    int32_t ll[2]={0,0}, lh[2]={108642,111765};
    CHECK(gc_restore_cal(g,sg,zc,ll,lh,3825,406645,0xFu,now)==GC_RES_OK);
    g->sync_limit=sig;
    CHECK(gc_command(g,GC_CMD_ARM,0,0,0,now)==GC_RES_OK);
    CHECK(g->state==GC_ST_HOLD && g->hold_mask==0x7u);
}
static void tick_neutral(GantryCore *g){ now+=GC_TICK_US; feed3(g); gc_tick(g,now,++hb,0,0,0,0); }
static void shift_pos(GantryCore *g,int32_t p0,int32_t p1,int32_t p2){
    int32_t cur[3]; for(unsigned i=0;i<3;++i) cur[i]=(int32_t)lroundf(gc_phys_pos(g,(uint8_t)i));
    int32_t tgt[3]={p0,p1,p2};
    for(unsigned i=0;i<3;++i){
        int32_t dp=tgt[i]-cur[i];
        while(dp!=0){
            int32_t step=dp>0?1000:-1000;
            if(abs(dp)<1000) step=dp;
            /* sign=-1: increasing physical pos = decreasing ang */
            ang[i]=(int16_t)((ang[i]-step)&8191); dp-=step;
            now+=GC_TICK_US; feed3(g);
        }
    }
    for(unsigned i=0;i<3;++i) g->v_phys[i]=0.0f;
}
int main(void){
    GantryCore g;
    /* CODEX-041 target preservation cases */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,54321,55882,now)==GC_RES_OK);
    CHECK(g.state==GC_ST_MOVE && g.lift_sync_active);
    CHECK((int32_t)g.move_req_target[0]==54321 && (int32_t)g.move_req_target[1]==55882);
    CHECK((int32_t)g.move_target[0]==54321 && (int32_t)g.move_target[1]==55882);
    CHECK(fabsf(g.lift_sync_delta[0]-54321.0f)<1 && fabsf(g.lift_sync_delta[1]-55882.0f)<1);
    CHECK(fabsf(g.lift_progress)<1e-4f);
    /* percent progress interpolation at 0.5 -> each own target midpoint */
    g.lift_progress=0.5f; g.lift_vprogress=0;
    /* simulate one tick with frozen? simply verify move_ref after tick neutral not possible state MOVE; drive tick */
    /* stop and reset for next cases */
    CHECK(gc_command(&g,GC_CMD_MOVE_STOP,0,0,0,now)==GC_RES_OK);
    for(int i=0;i<3000 && g.state!=GC_ST_HOLD;++i) tick_neutral(&g);
    CHECK(g.state==GC_ST_HOLD);

    init_cal(&g,8000.0f); shift_pos(&g,54183,55322,0); tick_neutral(&g);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,107642,110765,now)==GC_RES_OK);
    CHECK((int32_t)g.move_req_target[0]==107642 && (int32_t)g.move_req_target[1]==110765);
    CHECK((int32_t)g.move_target[0]==107642 && (int32_t)g.move_target[1]==110765);
    CHECK(fabsf(g.lift_sync_delta[0]-53459.0f)<3 && fabsf(g.lift_sync_delta[1]-55443.0f)<3);
    CHECK(gc_command(&g,GC_CMD_MOVE_STOP,0,0,0,now)==GC_RES_OK);
    for(int i=0;i<3000 && g.state!=GC_ST_HOLD;++i) tick_neutral(&g);

    init_cal(&g,8000.0f); shift_pos(&g,107511,110122,0); tick_neutral(&g);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,1000,1000,now)==GC_RES_OK);
    CHECK((int32_t)g.move_req_target[0]==1000 && (int32_t)g.move_req_target[1]==1000);
    CHECK((int32_t)g.move_target[0]==1000 && (int32_t)g.move_target[1]==1000);
    CHECK(fabsf(g.lift_sync_delta[0]+106511.0f)<3 && fabsf(g.lift_sync_delta[1]+109122.0f)<3);

    /* single-side near zero accepted, shared progress active */
    init_cal(&g,8000.0f); shift_pos(&g,1000,1000,0); tick_neutral(&g);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,1000,6000,now)==GC_RES_OK);
    CHECK(g.lift_sync_active && fabsf(g.lift_sync_delta[0])<1e-3f && fabsf(g.lift_sync_delta[1]-5000.0f)<3);
    CHECK((int32_t)g.move_req_target[1]==6000 && (int32_t)g.move_target[1]==6000);

    /* opposite directions rejected */
    init_cal(&g,8000.0f); shift_pos(&g,1000,1000,0); tick_neutral(&g);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,200,2000,now)==GC_RES_REJECTED && g.move_reject==GC_MOVE_REJ_TARGET);
    /* 目标附近混合方向小纠偏：每轴误差<=800允许，独立trim，不进入共享进度 */
    init_cal(&g,8000.0f); shift_pos(&g,1000,1000,0); tick_neutral(&g);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,900,1200,now)==GC_RES_OK);
    CHECK(g.state==GC_ST_MOVE && !g.lift_sync_active);
    CHECK((int32_t)g.move_req_target[0]==900 && (int32_t)g.move_req_target[1]==1200);
    CHECK((int32_t)g.move_target[0]==900 && (int32_t)g.move_target[1]==1200);
    CHECK(gc_command(&g,GC_CMD_MOVE_STOP,0,0,0,now)==GC_RES_OK);
    for(int i=0;i<3000 && g.state!=GC_ST_HOLD;++i) tick_neutral(&g);
    /* 误差超过trim阈值仍按相反方向拒绝 */
    init_cal(&g,8000.0f); shift_pos(&g,1000,1000,0); tick_neutral(&g);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,200,2000,now)==GC_RES_REJECTED && g.move_reject==GC_MOVE_REJ_TARGET);
    init_cal(&g,8000.0f); shift_pos(&g,1000,1000,0); tick_neutral(&g);
    /* incompatible target difference > sync_limit rejected */
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,2000,20000,now)==GC_RES_REJECTED && g.move_reject==GC_MOVE_REJ_TARGET);
    /* out of range rejected */
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,0,5000,now)==GC_RES_REJECTED && g.move_reject==GC_MOVE_REJ_RANGE);
    /* return to same height (both same target) accepted */
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,3000,3000,now)==GC_RES_OK);
    CHECK((int32_t)g.move_req_target[0]==3000 && (int32_t)g.move_req_target[1]==3000);

    /* 6000-count sync diff: freeze progress exactly, leading doesn't reverse, lagging catches up */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,40000,40000,now)==GC_RES_OK);
    g.lift_progress=0.5f; g.lift_vprogress=0.2f; /* ref=20000 both */
    shift_pos(&g,23000,17000,0); tick_neutral(&g);
    const float prog_before=g.lift_progress;
    CHECK(fabsf(g.lift_sync_err-6000.0f)<5.0f);
    /* one tick neutral: sensor values are now positions; freeze should hold progress */
    now+=GC_TICK_US; feed3(&g); gc_tick(&g,now,++hb,0,0,0,0);
    CHECK(fabsf(g.lift_progress-prog_before)<1e-6f);
    CHECK(g.vref[0] >= -0.01f); /* leading axis not pulled reverse */
    CHECK(g.vref[1] > 0.0f);    /* lagging axis catching up */
    CHECK(fabsf(g.lift_sync_err-6000.0f)<200.0f);

    /* arrival uses requested targets */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,5000,6000,now)==GC_RES_OK);
    g.lift_progress=1.0f; g.lift_vprogress=0.0f;
    shift_pos(&g,5000,6000,0);
    for(int i=0;i<100 && g.state==GC_ST_MOVE;++i) tick_neutral(&g);
    CHECK(g.state==GC_ST_HOLD && g.move_result==GC_MOVE_RES_DONE);
    CHECK(fabsf(g.hold_pos[0]-5000.0f)<1e-3f && fabsf(g.hold_pos[1]-6000.0f)<1e-3f);

    /* 7节：MOVE运行中越界保护（ID1上限108642，注入110300） */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,108500,108500,now)==GC_RES_OK);
    shift_pos(&g,110300,108500,0);
    now+=GC_TICK_US; feed3(&g); gc_tick(&g,now,++hb,0,0,0,0);
    CHECK(g.state==GC_ST_FAULT && g.fault==GC_FAULT_LIMIT && g.fault_detail==0);

    /* 7节：ID3初始低于软件下端(ext_low=3825)不应在ARM/HOLD误报LIMIT */
    init_cal(&g,8000.0f);
    for(int i=0;i<5;++i) tick_neutral(&g);
    CHECK(g.state==GC_ST_HOLD && g.fault==GC_FAULT_NONE);

    /* 7节：带初速度预测制动（e_sync=5000<stop，但lead 8000/lag0减速距离约2667 => 提前冻结） */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,40000,40000,now)==GC_RES_OK);
    g.lift_progress=0.5f; g.lift_vprogress=0.2f;
    shift_pos(&g,22500,17500,0); /* e_sync=5000 < stop6000 */
    g.v_phys[0]=8000.0f; g.v_phys[1]=0.0f;
    now+=GC_TICK_US; gc_tick(&g,now,++hb,0,0,0,0); /* 不重新feed，保留注入速度 */
    CHECK(fabsf(g.lift_progress-0.5f)<1e-6f);
    CHECK(g.lift_sync_err>=5000.0f && g.lift_sync_err<5100.0f);

    /* 7节：progress=1后一侧超目标300counts允许有界反向纠偏 */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,5000,6000,now)==GC_RES_OK);
    g.lift_progress=1.0f; g.lift_vprogress=0.0f;
    shift_pos(&g,5300,6000,0);
    now+=GC_TICK_US; gc_tick(&g,now,++hb,0,0,0,0);
    CHECK(g.vref[0] < -0.1f);
    CHECK(g.vref[0] >= -1500.1f);

    /* 7节：busy拒绝不覆盖在途任务结果与请求目标 */
    init_cal(&g,8000.0f);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,4000,4000,now)==GC_RES_OK);
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,6000,6000,now)==GC_RES_REJECTED);
    CHECK(g.move_reject==GC_MOVE_REJ_BUSY);
    CHECK(g.state==GC_ST_MOVE && g.move_result==GC_MOVE_RES_RUNNING);
    CHECK((int32_t)g.move_req_target[0]==4000 && fabsf(g.lift_sync_delta[0]-4000.0f)<1.0f);

    /* 动态超时：ID3长行程在低rpm下大于20s */
    init_cal(&g,8000.0f);
    g.rpm_param=120.0f;
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,1,300000,0,now)==GC_RES_OK); /* ext low->high within range? ext range3825..406645 target300000 valid */
    CHECK(g.move_timeout_us > 20000000u);
    /* 中程动态超时已加长基础余量：200rpm、50k行程应>10s */
    init_cal(&g,8000.0f);
    g.rpm_param=200.0f;
    CHECK(gc_command(&g,GC_CMD_MOVE_TO,0,50000,50000,now)==GC_RES_OK);
    CHECK(g.move_timeout_us > 10000000u);
    if(fails){fprintf(stderr,"FAILED %d\n",fails);return 1;}
    printf("ok gantry sync host tests\n"); return 0;
}
