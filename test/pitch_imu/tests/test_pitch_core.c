#include "pitch_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static int fails=0;
#define CHECK(c) do{ if(!(c)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#c); fails++;} }while(0)
#define PI 3.14159265358979323846f
static void init(PitchCore *c, bool ro, uint32_t *t)
{
    *t=100000u; pitch_core_init(c,ro,*t);
    pitch_core_heartbeat(c,1,*t);
    pitch_core_on_gm6020(c,1000,0,0,25,*t);
}
int main(void)
{
    PitchCore c; uint32_t t;
    /* mode confirmation & enable gating */
    init(&c,false,&t);
    CHECK(c.state==PITCH_ST_OFF && !c.enabled && c.mode==PITCH_MODE_UNKNOWN);
    CHECK(!pitch_core_enable(&c,t));                    /* UNKNOWN mode rejected */
    CHECK(!pitch_core_set_mode(&c,PITCH_MODE_CURRENT,false)); /* explicit confirm required */
    CHECK(pitch_core_set_mode(&c,PITCH_MODE_CURRENT,true));
    CHECK(c.mode==PITCH_MODE_CURRENT && c.mode_confirmed);
    CHECK(pitch_core_capture_zero(&c,t));
    CHECK(c.pitch_zero_valid && fabsf(c.pitch_angle_rad)<1e-5f);
    CHECK(pitch_core_record_limit(&c,false,t));        /* low tied to current zero */
    pitch_core_on_gm6020(&c,3000,0,0,25,t+1000);       /* unwrap +2000 counts */
    CHECK(fabsf(c.pitch_angle_rad - 2000.0f*2.0f*PI/8192.0f)<1e-4f);
    CHECK(pitch_core_record_limit(&c,true,t+1000));
    CHECK(c.limits_valid && c.angle_max_rad>c.angle_min_rad);
    CHECK(pitch_core_enable(&c,t+1000));
    CHECK(c.enabled && c.state==PITCH_ST_ARMED);
    /* angle outer + velocity inner output, saturation and antiwindup */
    c.angle_kp=2.0f; c.angle_kd=0.1f; c.vel_kp=0.5f; c.vel_ki=0.3f; c.vel_kff=0.1f;
    c.vel_limit=1.0f; c.out_limit=1000.0f;
    CHECK(pitch_core_set_target(&c,0.30f));
    for(int i=0;i<500;i++){ t+=1000u; pitch_core_heartbeat(&c,(uint32_t)(i+2),t); pitch_core_on_gm6020(&c,3000,0,0,25,t); pitch_core_tick(&c,t,1000u); }
    CHECK(c.out_cmd!=0 && c.out_cmd>=-1000 && c.out_cmd<=1000);
    CHECK(fabsf(c.vel_integral)<=1000.0f);
    /* feedback stale -> fault latch zero output; no auto slow descent */
    t+=100000u; pitch_core_tick(&c,t,1000u);
    CHECK(c.state==PITCH_ST_FAULT && c.fault==PITCH_FAULT_FEEDBACK);
    CHECK(!c.enabled && c.out_cmd==0 && pitch_core_should_send_zero(&c));
    pitch_core_tick(&c,t+1000,1000u); pitch_core_tick(&c,t+2000,1000u); pitch_core_tick(&c,t+3000,1000u); pitch_core_tick(&c,t+4000,1000u);
    CHECK(c.out_cmd==0 && !c.enabled);
    /* reset fault requires explicit re-enable */
    pitch_core_reset_fault(&c,t+5000);
    CHECK(c.state==PITCH_ST_OFF && c.fault==PITCH_FAULT_NONE && !c.enabled);

    /* temp >=80 latches fault */
    init(&c,false,&t);
    pitch_core_set_mode(&c,PITCH_MODE_VOLTAGE,true);
    pitch_core_capture_zero(&c,t);
    CHECK(pitch_core_enable(&c,t));
    pitch_core_on_gm6020(&c,1000,0,0,80,t+1000);
    pitch_core_tick(&c,t+2000,1000u);
    CHECK(c.state==PITCH_ST_FAULT && c.fault==PITCH_FAULT_TEMP && c.out_cmd==0);

    /* heartbeat timeout drops license and requires explicit re-enable */
    init(&c,false,&t);
    pitch_core_set_mode(&c,PITCH_MODE_CURRENT,true);
    pitch_core_capture_zero(&c,t);
    c.out_limit=500; c.angle_kp=1; CHECK(pitch_core_enable(&c,t));
    pitch_core_set_target(&c,0.05f);
    for(int i=0;i<10;i++){ t+=1000u; pitch_core_on_gm6020(&c,1000,0,0,25,t); pitch_core_tick(&c,t,1000u); }
    t+=300000u; pitch_core_on_gm6020(&c,1000,0,0,25,t); pitch_core_tick(&c,t,1000u);
    CHECK(!c.enabled && c.hb_lost_latched && c.state==PITCH_ST_OFF && c.out_cmd==0);
    pitch_core_heartbeat(&c,2,t);
    CHECK(!c.enabled); /* no auto re-enable after hb recovery */
    CHECK(pitch_core_enable(&c,t));

    /* readonly build never enables/outputs, but can calibrate limits */
    init(&c,true,&t);
    CHECK(c.state==PITCH_ST_READONLY && c.readonly);
    CHECK(pitch_core_capture_zero(&c,t));
    CHECK(pitch_core_record_limit(&c,false,t));
    pitch_core_set_mode(&c,PITCH_MODE_CURRENT,true);
    CHECK(!pitch_core_enable(&c,t));
    pitch_core_tick(&c,t+1000,1000u);
    CHECK(c.out_cmd==0 && !c.enabled);

    /* GM6020 wrap: 8190 -> 5 = +7 counts */
    init(&c,false,&t);
    c.pitch_unwrapped=8190; c.pitch_angle_raw=8190; c.have_pitch=true;
    CHECK(pitch_core_capture_zero(&c,t));
    pitch_core_on_gm6020(&c,5,0,0,25,t+2000);
    CHECK(pitch_core_angle_counts(&c)==7);

    /* estop latches and zero frames; no auto slow descent */
    init(&c,false,&t);
    pitch_core_set_mode(&c,PITCH_MODE_VOLTAGE,true);
    pitch_core_capture_zero(&c,t);
    c.out_limit=500; c.angle_kp=1; CHECK(pitch_core_enable(&c,t));
    pitch_core_estop(&c,t+1);
    CHECK(c.state==PITCH_ST_FAULT && c.fault==PITCH_FAULT_ESTOP && !c.enabled && c.out_cmd==0);
    if(fails){fprintf(stderr,"FAILED %d\n",fails);return 1;}
    printf("ok pitch core host tests\n"); return 0;
}
