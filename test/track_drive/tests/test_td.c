#include "td_core.h"
#include "mh_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int fails=0;
#define CHECK(c) do { if(!(c)){fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);fails++;} } while(0)
static uint32_t now_us;
static void feed(TdCore*c,float om0,float om1,uint8_t st0,uint8_t st1,uint8_t tm0,uint8_t tr0,uint8_t tm1,uint8_t tr1,uint32_t t){
    /* raw feedback: physical omega = sign * raw; set raw vel so sign*raw=om */
    uint16_t v0=0,v1=0;
    v0=(uint16_t)lroundf(((TD_SIGN_L*om0)/TD_VMAX_RADPS+1.0f)*0.5f*4095.0f);
    v1=(uint16_t)lroundf(((TD_SIGN_R*om1)/TD_VMAX_RADPS+1.0f)*0.5f*4095.0f);
    uint16_t tq=2048;
    td_feedback(c,0,(uint16_t)(32768+0),v0,tq,st0,tm0,tr0,t,t);
    td_feedback(c,1,(uint16_t)(32768+0),v1,tq,st1,tm1,tr1,t,t);
}
static void advance(TdCore*c,float om0,float om1,uint8_t st0,uint8_t st1,float dt,uint32_t n){
    for(uint32_t k=0;k<n;k++){ now_us+=(uint32_t)(dt*1e6f+0.5f); feed(c,om0,om1,st0,st1,25,26,25,26,now_us); td_tick(c,now_us); }
}
static void test_conv_and_gear(void){
    CHECK(fabsf(td_raw_pos_to_rad(32768))<1e-3f);
    CHECK(fabsf(td_raw_vel_to_radps(4095)-TD_VMAX_RADPS)<1e-3f);
    CHECK(fabsf(td_raw_tq_to_nm(4095)-TD_TMAX_NM)<1e-3f);
    CHECK(fabsf(td_speed_tier(0)-0.20f)<1e-6f && fabsf(td_speed_tier(6)-3.0f)<1e-6f);
    TdCore c; td_init(&c);
    CHECK(c.state==TD_ST_IDLE && c.torque_cmd[0]==0 && c.torque_cmd[1]==0);
    CHECK(td_set_side_mask(&c,TD_SIDE_LEFT) && td_set_dir(&c,-1) && td_set_speed_idx(&c,1) && td_set_torque_limit(&c,1.0f));
    CHECK(!td_set_speed_idx(&c,7) && !td_set_torque_limit(&c,3.0f) && !td_set_side_mask(&c,0));
    CHECK(fabsf(td_quantize_torque_nm(0.5f)-0.5f)<0.02f);
    CHECK(td_set_gains_side(&c,0,1.25f,0.4f,0.5f) && td_set_gains_side(&c,1,0.8f,0.6f,0.3f));
    CHECK(!td_set_gains_side(&c,2,1.0f,0.5f,0.5f) && !td_set_gains_side(&c,0,9.0f,0.5f,0.5f));
}
static void test_single_run_stop(void){
    TdCore c; td_init(&c); td_set_side_mask(&c,TD_SIDE_LEFT); td_set_speed_idx(&c,0); td_set_torque_limit(&c,0.5f);
    now_us=1000000u; feed(&c,0,0,0,0,25,26,25,26,now_us);
    CHECK(td_start(&c,now_us)); feed(&c,0,0,0,0,25,26,25,26,now_us); td_tick(&c,now_us); CHECK(c.state==TD_ST_ENABLE);
    now_us+=1000; td_on_enabled(&c,now_us); feed(&c,0,0,1,0,25,26,25,26,now_us); td_tick(&c,now_us); CHECK(c.state==TD_ST_RUN);
    advance(&c,0.05f,0,1,0,0.001f,1000u);
    CHECK(c.state==TD_ST_RUN && c.omega_ref[0]>0.1f && c.torque_cmd[0]>0 && c.torque_cmd[1]==0);
    CHECK(c.side_mask==TD_SIDE_LEFT);
    td_request_stop(&c,now_us); CHECK(c.state==TD_ST_STOPPING);
    advance(&c,0,0,1,0,0.001f,1000u); /* ramp down+settle */
    CHECK(c.state==TD_ST_DISABLING);
    td_set_disable_sent(&c,TD_SIDE_LEFT,now_us);
    now_us+=1000; feed(&c,0,0,0,0,25,26,25,26,now_us); td_tick(&c,now_us);
    CHECK(c.state==TD_ST_DONE && c.disabled_ack_mask==TD_SIDE_LEFT && c.end_reason==TD_END_STOPPED);
    CHECK(td_reset(&c,now_us) && c.state==TD_ST_IDLE);
}
static void test_dual_sync_and_temp(void){
    TdCore c; td_init(&c); td_set_side_mask(&c,TD_SIDE_BOTH); td_set_speed_idx(&c,1); td_set_torque_limit(&c,0.5f);
    now_us=2000000u; CHECK(td_start(&c,now_us)); feed(&c,0,0,0,0,25,26,25,26,now_us);
    feed(&c,0,0,0,0,25,26,25,26,now_us);
    td_tick(&c,now_us); now_us+=1000; td_on_enabled(&c,now_us); feed(&c,0,0,1,1,25,26,25,26,now_us); td_tick(&c,now_us); CHECK(c.state==TD_ST_RUN);
    /* 79 temp no fault */
    advance(&c,0.2f,0.2f,1,1,0.001f,100u);
    feed(&c,0.2f,0.2f,1,1,79,79,79,79,now_us); td_tick(&c,now_us); CHECK(c.state==TD_ST_RUN);
    /* sync: one side fast, other slow -> 0.2s derate */
    for(int k=0;k<800;k++){ now_us+=1000; feed(&c,0.6f,0.05f,1,1,25,26,25,26,now_us); td_tick(&c,now_us); }
    CHECK(c.sync_active || c.state==TD_ST_STOPPING);
    /* 80 temp MOS right fault */
    TdCore d; td_init(&d); td_set_side_mask(&d,TD_SIDE_BOTH); now_us=3000000u; td_start(&d,now_us); feed(&d,0,0,0,0,25,26,25,26,now_us); td_tick(&d,now_us);
    now_us+=1000; td_on_enabled(&d,now_us); feed(&d,0,0,1,1,25,26,25,26,now_us); td_tick(&d,now_us);
    now_us+=1000; feed(&d,0,0,1,1,25,26,80,26,now_us); td_tick(&d,now_us);
    CHECK(d.state==TD_ST_FAULT && d.fault==TD_FAULT_TEMP && d.torque_cmd[1]==0);
}
static void test_protections_and_estop(void){
    /* stall: ref .45, actual 0, torque saturates 0.5 for >600ms */
    TdCore c; td_init(&c); td_set_side_mask(&c,TD_SIDE_LEFT); td_set_speed_idx(&c,1); td_set_torque_limit(&c,0.5f);
    now_us=4000000u; CHECK(td_start(&c,now_us)); feed(&c,0,0,0,0,25,26,25,26,now_us); td_tick(&c,now_us);
    now_us+=1000; td_on_enabled(&c,now_us); feed(&c,0,0,1,0,25,26,25,26,now_us); td_tick(&c,now_us);
    for(int k=0;k<1600 && c.state==TD_ST_RUN;k++){ now_us+=1000; feed(&c,0,0,1,0,25,26,25,26,now_us); td_tick(&c,now_us); }
    CHECK(c.state==TD_ST_FAULT && (c.fault==TD_FAULT_STALL || c.fault==TD_FAULT_SPEED));
    /* feedback loss -> FEEDBACK */
    TdCore d; td_init(&d); td_set_side_mask(&d,TD_SIDE_BOTH); now_us=5000000u; td_start(&d,now_us); feed(&d,0,0,0,0,25,26,25,26,now_us); td_tick(&d,now_us);
    now_us+=1000; td_on_enabled(&d,now_us); feed(&d,0,0,1,1,25,26,25,26,now_us); td_tick(&d,now_us);
    now_us+=TD_FB_TIMEOUT_US+1000; td_tick(&d,now_us); CHECK(d.state==TD_ST_FAULT && d.fault==TD_FAULT_FEEDBACK);
    /* estop latched reset */
    TdCore e; td_init(&e); now_us=6000000u; td_start(&e,now_us); feed(&e,0,0,0,0,25,26,25,26,now_us); td_request_estop(&e,now_us);
    CHECK(e.state==TD_ST_FAULT && e.fault==TD_FAULT_ESTOP && td_reset(&e,now_us) && e.state==TD_ST_IDLE);
}
static void test_rear_wheel_hold(void){
    MhCore m; mh_init(&m); m.wheel_mask=0x0Cu; /* rear only: ID3 left-rear(ID3=>w2), ID4 right-rear(w3) */
    uint16_t ang[4]={1000,1100,1200,1300};
    now_us=7000000u;
    for(unsigned i=0;i<4;i++) mh_feedback(&m,(uint8_t)i,ang[i],0,0,25,now_us,now_us);
    CHECK(mh_command(&m,MH_CMD_ARM,0,0,0,0,now_us)==0);
    m.w[0].omega_radps=0.5f; /* 前轮可动，不要求静止 */
    CHECK(mh_command(&m,MH_CMD_HOLD,0,0,0,0,now_us)==0 && m.state==MH_ST_HOLD);
    now_us+=1000;
    mh_tick(&m,now_us,0,0,0,0,0,0);
    CHECK(m.out_current[0]==0 && m.out_current[1]==0);
    /* 后轮未停稳时拒绝捕获后轮 HOLD */
    MhCore m2; mh_init(&m2); m2.wheel_mask=0x0Cu;
    uint16_t ang2[4]={2000,2100,2200,2300}; now_us=7001000u;
    for(unsigned i=0;i<4;i++) mh_feedback(&m2,(uint8_t)i,ang2[i],0,0,25,now_us,now_us);
    CHECK(mh_command(&m2,MH_CMD_ARM,0,0,0,0,now_us)==0);
    m2.w[2].omega_radps=0.2f;
    CHECK(mh_command(&m2,MH_CMD_HOLD,0,0,0,0,now_us)!=0 && m2.state!=MH_ST_HOLD);
}
static void test_reverse_and_odom(void){
    TdCore c; td_init(&c); CHECK(td_set_side_mask(&c,TD_SIDE_BOTH)); CHECK(td_set_dir(&c,-1)); CHECK(td_set_speed_idx(&c,1));
    now_us=8000000u; CHECK(td_start(&c,now_us)); feed(&c,0,0,0,0,25,26,25,26,now_us); td_tick(&c,now_us); CHECK(c.state==TD_ST_ENABLE);
    now_us+=1000; td_on_enabled(&c,now_us); feed(&c,0,0,1,1,25,26,25,26,now_us); td_tick(&c,now_us); CHECK(c.state==TD_ST_RUN);
    for(int k=0;k<400;k++){ now_us+=1000; float om=c.omega_ref[0]*0.4f; feed(&c,om,om,1,1,25,26,25,26,now_us); td_tick(&c,now_us); }
    CHECK(c.omega_ref[0]<-0.1f && c.omega_ref[1]<-0.1f && c.torque_cmd[0]<0.0f && c.torque_cmd[1]<0.0f);
    TdCore d; td_init(&d); now_us=9000000u;
    td_feedback(&d,0,32768,2048,2048,0,25,26,now_us,now_us);
    now_us+=1000; td_feedback(&d,0,37768,2048,2048,0,25,26,now_us,now_us);
    CHECK(!d.track[0].odom_valid);
}
int main(void){ test_conv_and_gear(); test_single_run_stop(); test_dual_sync_and_temp(); test_protections_and_estop(); test_reverse_and_odom(); test_rear_wheel_hold(); if(!fails) printf("ok track_drive host tests\n"); return fails?1:0; }
