/* TASK-030 第7节 板1单板九轴只读联检
 * CAN1只收四轮0x201..0x204；CAN2只对达妙ID1..5逐台只读查参(0x7FF 0x33)和状态查询(0x7FF 0xCC)；
 * CAN3停发停收；禁止任何使能/MIT/失能/改号/写参/保存/设零/清故障。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "b1d_logic.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UART_BRR_115200 1042u
#define UART_RING 4096u
static uint8_t ur[UART_RING]; static uint16_t uh, ut;
static void upoll(void){ while(ut!=uh && (USART1->ISR & USART_ISR_TXE_TXFNF)){ USART1->TDR=ur[ut]; ut=(uint16_t)((ut+1u)%UART_RING);} }
static uint32_t uart_drops;
static void upush(const char *s,size_t n){ const size_t used=(size_t)((uh+UART_RING-ut)%UART_RING); if(n>UART_RING-1u-used){uart_drops++; return;} for(size_t i=0;i<n;i++){ur[uh]=(uint8_t)s[i]; uh=(uint16_t)((uh+1u)%UART_RING);} }
static void uprintf(const char *fmt,...){ char b[1024]; va_list ap; va_start(ap,fmt); int n=vsnprintf(b,sizeof b,fmt,ap); va_end(ap); if(n<=0)return; if(n>=(int)sizeof b)n=(int)sizeof b-1; upush(b,(size_t)n); }
static void uart1_init(void){ RCC->AHB4ENR|=RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR; GPIOA->MODER=(GPIOA->MODER&~((3u<<18)|(3u<<20)))|(2u<<18)|(2u<<20); GPIOA->AFR[1]=(GPIOA->AFR[1]&~((0xfu<<4)|(0xfu<<8)))|(7u<<4)|(7u<<8); RCC->APB2ENR|=RCC_APB2ENR_USART1EN; (void)RCC->APB2ENR; USART1->CR1=0; USART1->CR2=0; USART1->CR3=0; USART1->BRR=UART_BRR_115200; USART1->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE; }

#define NDEV 5u
#define NRID 8u
#define NQ (NDEV*(NRID+1u))
static const uint8_t rids[NRID] = {8u,7u,10u,14u,21u,22u,23u,9u};
typedef struct {
    uint32_t frames, status_frames, read_replies, timeouts, mismatches;
    uint64_t last_us, last_status_us, tx_submit_last_us;
    uint8_t reg_valid[NRID]; uint8_t rmask; uint32_t reg[NRID];
    Mc02DamiaoFeedback fb; bool fb_valid;
} Dev;
static Dev dev[NDEV];
static struct { uint32_t frames, start_frames, stale_rounds; uint64_t last_us, max_gap_us; uint16_t angle; int16_t rpm, cur; uint8_t temp; bool valid; } wheel[4];
static uint32_t round_rx1_start, round_rx2_start, round_ep_start, round_ew_start, round_bof_start;
static uint8_t last_lec; static uint64_t last_lec_us;
static uint32_t qidx, rounds;
static B1dRoundTrack wtr[4];
static uint64_t last_query;
static Mc02CanTxRequest qreq; static B1dQuery q;
static uint64_t rx_bad_bus, rx_bad_id;
static bool run_scan = true;

static uint32_t get_le32(const uint8_t *d){ return (uint32_t)d[0]|((uint32_t)d[1]<<8)|((uint32_t)d[2]<<16)|((uint32_t)d[3]<<24); }
static void send_query(uint64_t now)
{
    if (q.tx_pending || q.waiting) return;
    if (qidx >= NQ) qidx = 0;
    const uint8_t d = (uint8_t)(qidx / (NRID+1u) + 1u);
    const uint8_t slot = (uint8_t)(qidx % (NRID+1u));
    const bool is_status = (slot == NRID);
    const uint8_t rid = is_status ? 0u : rids[slot];
    uint8_t p[8] = {0};
    p[0] = d;
    if (is_status) p[2] = 0xCCu; else { p[2] = 0x33u; p[3] = rid; }
    if (Mc02Can_SendRequest(MC02_CAN_BUS2, 0x7FFu, is_status ? 8u : 4u, p, &qreq) != HAL_OK) { q.tx_fail++; qidx++; last_query=(uint64_t)now; return; }
    (void)b1d_q_begin_tx(&q, d, rid, is_status, (uint32_t)now);
}
static void print_round(uint64_t now)
{
    FDCAN_ProtocolStatusTypeDef ps; FDCAN_ErrorCountersTypeDef ec;
    memset(&ps,0,sizeof ps); memset(&ec,0,sizeof ec);
    (void)HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps);
    (void)HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
    const bool lec_err = (ps.LastErrorCode >= 1u && ps.LastErrorCode <= 6u);
    if (lec_err) { last_lec = (uint8_t)ps.LastErrorCode; last_lec_us = now; }
    uprintf("B1D_ROUND,%lu,t=%lu\r\n",(unsigned long)rounds,(unsigned long)now);
    for (unsigned i=0;i<4;i++) {
        const bool fresh = wheel[i].valid && (uint64_t)(now - wheel[i].last_us) < 200000u;
        b1d_track_round(&wtr[i], wheel[i].frames, fresh, (uint32_t)wheel[i].max_gap_us);
        uprintf("B1D_W,%u,valid=%u,fresh=%u,frames=%lu,dframes=%lu,dwin=%lu,age_us=%ld,wgap_us=%lu,max_gap_us=%lu,zero_rounds=%lu,stale_rounds=%lu,angle=%u,rpm=%d,cur=%d,temp=%u\r\n",
                i+1u,(unsigned)wheel[i].valid,(unsigned)fresh,(unsigned long)wheel[i].frames,
                (unsigned long)(wheel[i].frames - wheel[i].start_frames),(unsigned long)wtr[i].window_frames,
                wheel[i].valid?(long)(now-wheel[i].last_us):-1L,(unsigned long)wheel[i].max_gap_us,
                (unsigned long)wtr[i].max_gap_us,(unsigned long)wtr[i].consecutive_zero,(unsigned long)wtr[i].stale_rounds,
                (unsigned)wheel[i].angle,(int)wheel[i].rpm,(unsigned)wheel[i].cur,(unsigned)wheel[i].temp);
        wheel[i].start_frames = wheel[i].frames; wheel[i].max_gap_us = 0;
    }
    for (unsigned i=0;i<NDEV;i++) {
        Dev *v=&dev[i];
        const bool fresh=v->fb_valid && (uint64_t)(now-v->last_us)<200000u;
        unsigned mask=0; for(unsigned k=0;k<NRID;k++) if(v->reg_valid[k]) mask|=1u<<k;
        const float pm=v->reg_valid[4]?*(const float*)&v->reg[4]:0.0f;
        const float vm=v->reg_valid[5]?*(const float*)&v->reg[5]:0.0f;
        const float tm=v->reg_valid[6]?*(const float*)&v->reg[6]:0.0f;
        uprintf("B1D_DEV,%u,frames=%lu,regmask=0x%02X,rmask=0x%02X,esc=%lu,master=%lu,mode=%lu,ver=%lu,pmax=%.4f,vmax=%.4f,tmax=%.4f,to=%lu,"
                "fb=%u,fresh=%u,status=%u,tmos=%u,trotor=%u,pos=%.4f,vel=%.4f,tq=%.3f,read_replies=%lu,status_frames=%lu,timeouts=%lu,mismatch=%lu,age_us=%ld\r\n",
                i+1u,(unsigned long)v->frames,mask,(unsigned)v->rmask,
                (unsigned long)v->reg[0],(unsigned long)v->reg[1],(unsigned long)v->reg[2],(unsigned long)v->reg[3],
                (double)pm,(double)vm,(double)tm,(unsigned long)v->reg[7],
                (unsigned)v->fb_valid,(unsigned)fresh,(unsigned)v->fb.status,(unsigned)v->fb.mos_temp,(unsigned)v->fb.rotor_temp,
                (double)v->fb.position_rad,(double)v->fb.velocity_radps,(double)v->fb.torque_nm,
                (unsigned long)v->read_replies,(unsigned long)v->status_frames,
                (unsigned long)v->timeouts,(unsigned long)v->mismatches,v->last_us?(long)(now-v->last_us):-1L);
        v->rmask = 0;
    }
    const uint32_t drx1=g_mc02_can_stats.rx_frames[0]-round_rx1_start;
    const uint32_t drx2=g_mc02_can_stats.rx_frames[1]-round_rx2_start;
    const uint32_t dep=g_mc02_can_stats.error_passive[0]-round_ep_start;
    const uint32_t dew=g_mc02_can_stats.error_warnings[0]-round_ew_start;
    const uint32_t dbo=g_mc02_can_stats.bus_offs[0]-round_bof_start;
    round_rx1_start=g_mc02_can_stats.rx_frames[0]; round_rx2_start=g_mc02_can_stats.rx_frames[1];
    round_ep_start=g_mc02_can_stats.error_passive[0]; round_ew_start=g_mc02_can_stats.error_warnings[0]; round_bof_start=g_mc02_can_stats.bus_offs[0];
    uprintf("B1D_BUS,bus_off1=%u,psr_bo=%lu,psr_ep=%lu,psr_ew=%lu,lec=%lu,last_lec=%u,last_lec_age_us=%ld,tec=%lu,rec=%lu,cel=%lu,"
            "ep_active=%u,ew_active=%u,busoff_active=%u,ep_evt=%lu,ew_evt=%lu,busoff_evt=%lu,dep_evt=%lu,dew_evt=%lu,dbusoff_evt=%lu,"
            "rx1=%lu,drx1=%lu,rej1=%lu,fifo_lost1=%lu,qdrop1=%lu,qpeak1=%lu,rx2=%lu,drx2=%lu,rej2=%lu,"
            "rx3=%lu,rej3=%lu,txok=%lu,txfail=%lu,qto=%lu,bad=%lu,uart_drops=%lu\r\n",
            (unsigned)ps.BusOff,(unsigned long)ps.BusOff,(unsigned long)ps.ErrorPassive,(unsigned long)ps.Warning,
            (unsigned long)ps.LastErrorCode,(unsigned)last_lec,last_lec_us?(long)(now-last_lec_us):-1L,
            (unsigned long)ec.TxErrorCnt,(unsigned long)ec.RxErrorCnt,(unsigned long)ec.ErrorLogging,
            (unsigned)ps.ErrorPassive,(unsigned)ps.Warning,(unsigned)ps.BusOff,
            (unsigned long)g_mc02_can_stats.error_passive[0],(unsigned long)g_mc02_can_stats.error_warnings[0],(unsigned long)g_mc02_can_stats.bus_offs[0],
            (unsigned long)dep,(unsigned long)dew,(unsigned long)dbo,
            (unsigned long)g_mc02_can_stats.rx_frames[0],(unsigned long)drx1,(unsigned long)g_mc02_can_stats.rx_rejected[0],
            (unsigned long)g_mc02_can_stats.rx_fifo_lost[0],(unsigned long)g_mc02_can_stats.rx_queue_drops[0],(unsigned long)g_mc02_can_stats.rx_queue_peak[0],
            (unsigned long)g_mc02_can_stats.rx_frames[1],(unsigned long)drx2,(unsigned long)g_mc02_can_stats.rx_rejected[1],
            (unsigned long)g_mc02_can_stats.rx_frames[2],(unsigned long)g_mc02_can_stats.rx_rejected[2],
            (unsigned long)q.tx_ok,(unsigned long)q.tx_fail,(unsigned long)q.timeouts,(unsigned long)(rx_bad_bus+rx_bad_id),(unsigned long)uart_drops);
}

void SystemClock_Config(void); void MPU_Config(void);
int main(void)
{
    MPU_Config(); HAL_Init(); SystemClock_Config(); MX_GPIO_Init();
    MX_FDCAN1_Init(); MX_FDCAN2_Init(); MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1,&hfdcan2,&hfdcan3)!=HAL_OK) Error_Handler();
    uart1_init();
    memset(dev,0,sizeof dev); memset(wheel,0,sizeof wheel); b1d_q_init(&q); for(unsigned i=0;i<4;i++) b1d_track_init(&wtr[i],0);
    uprintf("\r\nB1D READY (TASK-030 sec7 read-only): CAN1 wheels RX only, CAN2 Damiao ID1-5 read-only, CAN3 disabled\r\n");
    uint64_t last_status = 0;
    for (;;) {
        Mc02Can_Poll(); Mc02Can_TxPoll();
        const uint64_t now = Mc02Can_TimeUs64();
        if (q.tx_pending && !qreq.Pending) {
            const bool txok = (qreq.Flags & FDCAN_TX_EVENT) != 0;
            b1d_q_tx_done(&q, txok, (uint32_t)now);
            if (!txok) { qidx++; last_query = now; }
        }
        if (b1d_q_timeout(&q, (uint32_t)now)) { dev[q.dev-1u].timeouts++; qidx++; last_query = now; }
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            if (f.bus == MC02_CAN_BUS1 && f.id >= 0x201u && f.id <= 0x204u && f.dlc == 8u) {
                Mc02C620Feedback c; if (!Mc02Can_DecodeC620(f.id,f.data,&c)) continue;
                unsigned k=(unsigned)(f.id-0x201u);
                if (wheel[k].valid && f.rx_us > wheel[k].last_us && (f.rx_us - wheel[k].last_us) > wheel[k].max_gap_us)
                    wheel[k].max_gap_us = f.rx_us - wheel[k].last_us;
                wheel[k].frames++; wheel[k].last_us=f.rx_us; wheel[k].angle=c.angle_raw; wheel[k].rpm=c.rpm; wheel[k].cur=c.current_raw; wheel[k].temp=c.temp_c; wheel[k].valid=true;
            } else if (f.bus == MC02_CAN_BUS2 && f.id == 0x000u && f.dlc == 8u) {
                const uint8_t d=(uint8_t)(f.data[0]&0x0fu);
                if (d < 1u || d > NDEV) { rx_bad_id++; continue; }
                Dev *v=&dev[d-1u]; v->frames++;
                if (f.data[1]==0u && f.data[2]==0x33u) {
                    const B1dRxResult rr = b1d_q_read_reply(&q, d, f.data[3], (uint32_t)f.rx_us, (uint32_t)now);
                    if (rr == B1D_RX_READ_MATCH) {
                        for (unsigned k=0;k<NRID;k++) if (rids[k]==f.data[3]) { v->reg[k]=get_le32(&f.data[4]); v->reg_valid[k]=1u; v->rmask |= (uint8_t)(1u<<k); }
                        v->read_replies++; qidx++; last_query = now;
                    } else if (rr == B1D_RX_MISMATCH) v->mismatches++;
                } else {
                    Mc02DamiaoFeedback fb;
                    if (Mc02Can_DecodeDamiaoFeedback(f.data,&fb)) {
                        v->fb=fb; v->fb_valid=true; v->status_frames++; v->last_us=f.rx_us; v->last_status_us=f.rx_us;
                        if (b1d_q_status_frame(&q, d, (uint32_t)f.rx_us, (uint32_t)now) == B1D_RX_STATUS_MATCH) { qidx++; last_query = now; }
                    }
                }
            } else if (f.bus == MC02_CAN_BUS1 || f.bus == MC02_CAN_BUS2) rx_bad_bus++;
        }
        if (!q.tx_pending && !q.waiting && run_scan && (uint32_t)(now - last_query) >= 1000u) send_query(now);
        if ((uint32_t)(now - last_status) >= 2000000u) {
            last_status = now;
            print_round(now); rounds++; /* CAN2暂停时仍保留CAN1周期打印 */
        }
        if (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            const uint8_t ch=(uint8_t)(USART1->RDR&0xffu);
            if (USART1->ISR & (USART_ISR_ORE|USART_ISR_FE|USART_ISR_NE|USART_ISR_PE)) USART1->ICR=0xffffffffu;
            if (ch=='s'||ch=='S') { print_round(now); rounds++; }
            else if (ch=='p'||ch=='P') { run_scan=!run_scan; uprintf("# CAN2 SCAN %s (CAN1 print stays ON)\r\n",run_scan?"ON":"OFF"); }
        }
        upoll();
    }
}
void Error_Handler(void){ __disable_irq(); for(;;){} }
void SystemClock_Config(void){ RCC_OscInitTypeDef o={0}; RCC_ClkInitTypeDef c={0}; HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY); __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0); while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){} o.OscillatorType=RCC_OSCILLATORTYPE_HSE; o.HSEState=RCC_HSE_ON; o.PLL.PLLState=RCC_PLL_ON; o.PLL.PLLSource=RCC_PLLSOURCE_HSE; o.PLL.PLLM=2; o.PLL.PLLN=40; o.PLL.PLLP=1; o.PLL.PLLQ=6; o.PLL.PLLR=2; o.PLL.PLLRGE=RCC_PLL1VCIRANGE_3; o.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE; o.PLL.PLLFRACN=0; if(HAL_RCC_OscConfig(&o)!=HAL_OK) Error_Handler(); c.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1; c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider=RCC_SYSCLK_DIV1; c.AHBCLKDivider=RCC_HCLK_DIV2; c.APB3CLKDivider=RCC_APB3_DIV2; c.APB1CLKDivider=RCC_APB1_DIV2; c.APB2CLKDivider=RCC_APB2_DIV2; c.APB4CLKDivider=RCC_APB4_DIV2; if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_3)!=HAL_OK) Error_Handler(); }
void MPU_Config(void){ MPU_Region_InitTypeDef m={0}; HAL_MPU_Disable(); m.Enable=MPU_REGION_ENABLE; m.Number=MPU_REGION_NUMBER0; m.BaseAddress=0x0; m.Size=MPU_REGION_SIZE_4GB; m.SubRegionDisable=0x87; m.TypeExtField=MPU_TEX_LEVEL0; m.AccessPermission=MPU_REGION_NO_ACCESS; m.DisableExec=MPU_INSTRUCTION_ACCESS_DISABLE; m.IsShareable=MPU_ACCESS_SHAREABLE; m.IsCacheable=MPU_ACCESS_NOT_CACHEABLE; m.IsBufferable=MPU_ACCESS_NOT_BUFFERABLE; HAL_MPU_ConfigRegion(&m); HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT); }
