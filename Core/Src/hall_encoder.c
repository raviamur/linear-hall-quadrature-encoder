/* Linear Hall encoder F103 v0.5 - experimental Axis 0 angular LUT. */
#include "hall_encoder.h"
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include "fast_atan2.h"
#include "axis0_angle_lut.h"
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif

/* First four-wire ODrive-only test: set to 0 for Hall operation. */
#define BOOT_QUAD_TEST 0
#define CAL_ADDR 0x0800FC00UL
#define CAL_MAGIC 0x48414C31UL
#define PI_F 3.14159265359f
#define SCALE (256.0f / (2.0f * PI_F))
#define DIRECTION 1
#define MAX_STEPS 32
#define HISTORY_LEN 64U

//typedef enum { IDLE, CAL, RUN, TEST, FAULT } Mode;
typedef enum { IDLE, CAL, RUN, TEST, FAULT, WAVE } Mode;
typedef struct { uint32_t magic; float offset[3], gain[3]; uint32_t check; } Calibration;
static Calibration cal;
static volatile Mode mode = IDLE;
/* Main-loop diagnostic flag; independent of encoder operating mode. */
static uint8_t wave_enabled;
/* Default OFF on every boot; toggle only in IDLE using l. */
static volatile uint8_t lut_enabled;
static uint16_t dma[6] __attribute__((aligned(4)));
static volatile uint16_t raw[3], lo[3], hi[3];
static volatile int32_t count;
static volatile float angle;
static float residual;
static uint16_t median_prev[2][3];
static uint8_t median_ready;
static volatile uint16_t filtered[3];
static inline uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
    if(a>b){uint16_t t=a;a=b;b=t;}
    if(b>c)b=c;
    return a>b?a:b;
}
static uint8_t initialized, quad;
static volatile uint32_t samples, max_cycles, faults;
static uint32_t last_cycle;
/* RUN-only history: 64 samples preceding the offending sample. */
typedef struct { uint32_t sample, cycle; uint16_t hall[3]; } HallHistory;
static HallHistory history[HISTORY_LEN];
static uint32_t history_head, history_used;
typedef struct {
    uint32_t sample, cycle, reason, emitted;
    uint16_t hall[3], filtered_hall[3];
    float previous_angle, current_angle, delta, alpha, beta, demand, remaining;
    int32_t count;
} FaultEvent;
static FaultEvent event;
static volatile uint8_t event_valid;

static const uint8_t states[4] = {0,2,3,1};
static uint8_t rx;
static volatile uint8_t command;
static volatile uint8_t uart_rearm;

static void send(const char *s) { HAL_UART_Transmit(&huart1,(uint8_t*)s,strlen(s),100); }
static uint32_t lock(void) { uint32_t p=__get_PRIMASK(); __disable_irq(); return p; }
static void unlock(uint32_t p) { __set_PRIMASK(p); }
static void step(int dir) {
    quad=(quad+(dir>0?1:3))&3;
    uint32_t v=states[quad];
    uint32_t set=((v&2)?ENC_A_Pin:0)|((v&1)?ENC_B_Pin:0);
    GPIOB->BSRR=set|((uint32_t)((ENC_A_Pin|ENC_B_Pin)&~set)<<16);
    /* At least 2 us between successive edges. */
    uint32_t start=DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT-start)<144U) {}
    count += dir;
}
static uint32_t checksum(const Calibration *c) {
    uint32_t h=2166136261u;
    const uint8_t *p=(const uint8_t*)c;
    for (unsigned i=0;i<offsetof(Calibration,check);i++) h=(h^p[i])*16777619u;
    return h;
}
static int valid(const Calibration *c) {
    if(c->magic!=CAL_MAGIC || c->check!=checksum(c)) return 0;
    for(int i=0;i<3;i++) if(!isfinite(c->offset[i]) || !isfinite(c->gain[i]) || c->offset[i]<0 || c->offset[i]>4095 || c->gain[i]<=0 || c->gain[i]>0.006667f) return 0;
    return 1;
}
static int load(void) { memcpy(&cal,(const void*)CAL_ADDR,sizeof cal); return valid(&cal); }
static int store(void) {
    FLASH_EraseInitTypeDef e={0}; uint32_t err=0;
    e.TypeErase=FLASH_TYPEERASE_PAGES; e.PageAddress=CAL_ADDR; e.NbPages=1;
    cal.magic=CAL_MAGIC; cal.check=checksum(&cal);
    if(HAL_FLASH_Unlock()!=HAL_OK) return 0;
    int ok=HAL_FLASHEx_Erase(&e,&err)==HAL_OK;
    /* Commit magic last. A partial write is rejected on next boot. */
    for(unsigned j=4;ok && j<sizeof cal;j+=2) {
        uint16_t v; memcpy(&v,(const uint8_t*)&cal+j,2);
        ok=HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,CAL_ADDR+j,v)==HAL_OK;
    }
    for(unsigned j=0;ok && j<4;j+=2) {
        uint16_t v; memcpy(&v,(const uint8_t*)&cal+j,2);
        ok=HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,CAL_ADDR+j,v)==HAL_OK;
    }
    HAL_FLASH_Lock();
    return ok && memcmp(&cal,(const void*)CAL_ADDR,sizeof cal)==0;
}
static void begin_cal(void) {
    uint32_t p=lock(); mode=CAL; initialized=0;
    for(int i=0;i<3;i++){lo[i]=4095;hi[i]=0;}
    unlock(p); send("Calibration: rotate several turns, then g.\r\n");
}
static void run(void) {
    uint32_t p=lock(); initialized=0; median_ready=0; residual=0; last_cycle=0; history_head=0; history_used=0; event_valid=0; mode=RUN; unlock(p);
    send("Encoder running. CPR=3840\r\n");
}
//static void fault(void) { faults++; mode=FAULT; }
static volatile uint32_t fault_reason = 0;

static void fault(uint32_t reason)
{
    fault_reason = reason;
    faults++;
    mode = FAULT;
}
/* Called only from the ADC callback, before the original fault latch. */
static void capture_event(uint32_t reason, uint32_t cycle, const uint16_t *v,
                          float prev, float a, float d, float alpha, float beta,
                          float demand, unsigned emitted) {
    event.sample=samples; event.cycle=cycle; event.reason=reason;
    for(unsigned i=0;i<3;i++) {event.hall[i]=v[i]; event.filtered_hall[i]=filtered[i];}
    event.previous_angle=prev; event.current_angle=a; event.delta=d;
    event.alpha=alpha; event.beta=beta; event.demand=demand;
    event.remaining=residual; event.emitted=emitted; event.count=count;
    event_valid=1;
}
static void acquire(const uint16_t *v) {
    uint32_t start=DWT->CYCCNT;
    GPIOB->BSRR=TIMING_Pin;
    samples++;
    for(int i=0;i<3;i++) raw[i]=v[i];
    if(mode==CAL) {
        for(int i=0;i<3;i++){if(v[i]<lo[i])lo[i]=v[i];if(v[i]>hi[i])hi[i]=v[i];}
    } else if(mode==RUN) {
        if(last_cycle && (uint32_t)(start-last_cycle)>43200U) {fault(1);goto done;}
        last_cycle=start;
        /* Prime with two real samples, never zero-filled history. */
        if(median_ready<2U) {
            for(unsigned i=0;i<3;i++) median_prev[median_ready][i]=v[i];
            median_ready++;
            goto done;
        }
        for(unsigned i=0;i<3;i++) {
            filtered[i]=median3(median_prev[0][i],median_prev[1][i],v[i]);
            median_prev[0][i]=median_prev[1][i];
            median_prev[1][i]=v[i];
        }
        float h1=(filtered[0]-cal.offset[0])*cal.gain[0];
        float h2=(filtered[1]-cal.offset[1])*cal.gain[1];
        float h3=(filtered[2]-cal.offset[2])*cal.gain[2];
       // float a=atan2f((h2-h3)*0.577350269f,(2*h1-h2-h3)*0.333333333f);
        if(lut_enabled) {
            /* Use the exact normalization employed to derive the LUT. */
            h1=(filtered[0]-2103.5f)*(2.0f/3983.0f);
            h2=(filtered[1]-2111.5f)*(2.0f/3967.0f);
            h3=(filtered[2]-2111.5f)*(2.0f/3967.0f);
        }
        float beta=(h2-h3)*0.577350269f;
        float alpha=(2*h1-h2-h3)*0.333333333f;
        float a=fast_atan2f(beta,alpha);
        if(lut_enabled) a=axis0_correct_angle(a);
        if(!initialized){angle=a;initialized=1;goto done;}
        float prev=angle;
        float d=a-angle; angle=a;
        if(d>PI_F)d-=2*PI_F; else if(d< -PI_F)d+=2*PI_F;
        residual+=d*SCALE*DIRECTION;
        float demand=residual;
        unsigned n=0;
       /* while(residual>=0.75f || residual<=-0.75f) {
            if(n++>=MAX_STEPS || (uint32_t)(DWT->CYCCNT-start)>27600U){fault();break;}
            int dir=residual>0?1:-1; step(dir); residual-=dir;
        }*/
        while(residual >= 0.75f || residual <= -0.75f)
        {
            if(n++ >= MAX_STEPS)
            {
                capture_event(2,start,v,prev,a,d,alpha,beta,demand,n-1U);
                fault(2);
                break;
            }

            if((uint32_t)(DWT->CYCCNT-start) > 27600U)
            {
                capture_event(3,start,v,prev,a,d,alpha,beta,demand,n-1U);
                fault(3);
                break;
            }

            int dir = residual > 0 ? 1 : -1;
            step(dir);
            residual -= dir;
        }
    }
done:
    /* Keep the preceding history frozen once a fault is latched. */
    if(mode==RUN) {
        HallHistory *h=&history[history_head];
        h->sample=samples; h->cycle=start;
        for(unsigned i=0;i<3;i++) h->hall[i]=v[i];
        history_head=(history_head+1U)&(HISTORY_LEN-1U);
        if(history_used<HISTORY_LEN) history_used++;
    }
    GPIOB->BSRR=(uint32_t)TIMING_Pin<<16;
    uint32_t elapsed=DWT->CYCCNT-start;
    if(elapsed>max_cycles)max_cycles=elapsed;
   // if(mode==RUN && elapsed>=28800U)fault();
    if(mode==RUN && elapsed>=28800U)fault(4);
}
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h){if(h==&hadc1)acquire(dma);}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h){if(h==&hadc1)acquire(dma+3);}
//void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h){if(h==&hadc1)fault();}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h)
{
    if(h == &hadc1)
        fault(5);
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h){if(h==&huart1){command=rx; if(HAL_UART_Receive_IT(h,&rx,1)!=HAL_OK)uart_rearm=1;}}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h){if(h==&huart1)uart_rearm=1;}
static void start_adc(void) {
    if(HAL_ADC_Start_DMA(&hadc1,(uint32_t*)dma,6)!=HAL_OK)Error_Handler();
    __HAL_TIM_SET_COUNTER(&htim3,0);
    if(HAL_TIM_Base_Start(&htim3)!=HAL_OK)Error_Handler();
}
void Encoder_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    if(HAL_ADCEx_Calibration_Start(&hadc1)!=HAL_OK)Error_Handler();
    if(HAL_UART_Receive_IT(&huart1,&rx,1)!=HAL_OK)Error_Handler();
    start_adc();
    send("\r\nLinear Hall F103 v0.5 Axis0 LUT (OFF at boot) | p,c,g,t,s,r,w,x,f,l\r\n");
    if(BOOT_QUAD_TEST){mode=TEST;send("BOOT quadrature test: 1000 counts/s\r\n");}
    else if(load()){send("Stored calibration loaded\r\n");run();}
    else begin_cal();
}
void Encoder_Poll(void) {
    //static uint32_t tick, report, led;
	static uint32_t tick, report, led, wave_tick;
    char b[200];
    if(uart_rearm){uart_rearm=0; if(HAL_UART_Receive_IT(&huart1,&rx,1)!=HAL_OK)uart_rearm=1;}
    uint32_t now=HAL_GetTick();
    if(mode==TEST && now!=tick){tick=now;step(1);}
    if(now-led>=(mode==FAULT?100U:500U)){led=now;HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13);}
    uint32_t p=lock(); uint8_t c=command;command=0;unlock(p);
    if(c=='t'){mode=TEST;send("Test: nominal 1000 counts/s\r\n");}
    if(c=='s'){mode=IDLE;wave_enabled=0;send("Stopped\r\n");}
    if(c == 'w')
    {
        wave_enabled = 1;
        wave_tick = now;
        send("WAVE_START\r\nms,U,V,W,U_filtered,V_filtered,W_filtered\r\n");
    }
    if(c=='x'){wave_enabled=0;send("WAVE_END\r\n");}
    if(c=='l') {
        if(mode!=IDLE) send("Stop ODrive axis, then s before LUT toggle\r\n");
        else {lut_enabled=!lut_enabled;send(lut_enabled?"Axis0 LUT ON; r to run; recalibrate ODrive offset\r\n":"Axis0 LUT OFF; r to run; recalibrate ODrive offset\r\n");}
    }
    if(c=='c'){lut_enabled=0;begin_cal();}
    if(c=='r'){mode=IDLE;if(load())run();else begin_cal();}
    if(c=='g' && mode==CAL){
        p=lock();uint16_t l[3],h[3];int ok=1;
        for(int i=0;i<3;i++){l[i]=lo[i];h[i]=hi[i];if((int)h[i]-(int)l[i]<300)ok=0;}
        if(ok)mode=IDLE;
        unlock(p);
        if(!ok)send("Insufficient range\r\n");
        else {
            for(int i=0;i<3;i++){cal.offset[i]=(h[i]+l[i])*0.5f;cal.gain[i]=2.0f/(h[i]-l[i]);if(l[i]<=2 || h[i]>=4093)send("WARNING ADC clipping\r\n");}
            HAL_TIM_Base_Stop(&htim3);HAL_ADC_Stop_DMA(&hadc1);
            ok=store();start_adc();
            if(ok){send("Calibration saved to flash\r\n");run();}
            else send("ERROR saving calibration; encoder stopped\r\n");
        }
    }
    if(mode==CAL && now-report>=1000){report=now;snprintf(b,sizeof b,"H1 %u-%u H2 %u-%u H3 %u-%u\r\n",lo[0],hi[0],lo[1],hi[1],lo[2],hi[2]);send(b);}
    if(c=='p'){
        p=lock();int32_t n=count, a=(int32_t)(angle*1000);uint32_t k=samples,m=max_cycles,f=faults;Mode md=mode;uint16_t x=raw[0],y=raw[1],z=raw[2];unlock(p);
        snprintf(b,sizeof b,"Mode:%u Count:%ld Angle_mrad:%ld Hall:%u %u %u Samples:%lu Max_us:%lu Faults:%lu\r\n",(unsigned)md,(long)n,(long)a,x,y,z,(unsigned long)k,(unsigned long)((m+71)/72),(unsigned long)f);send(b);
        snprintf(b, sizeof b, "Fault reason: %lu\r\n", (unsigned long)fault_reason);
        send(b);
        send(lut_enabled?"Axis0 LUT: ON\r\n":"Axis0 LUT: OFF\r\n");
    }

    if(c=='f') {
        /* Main-loop printing only; no UART transmission in the ADC ISR.
           A captured event and its history stay frozen until run() is called. */
        if(!event_valid) send("No captured step/timing fault since last RUN\r\n");
        else {
            float mag2=event.alpha*event.alpha+event.beta*event.beta;
            float abs_demand=event.demand<0?-event.demand:event.demand;
            unsigned requested=(unsigned)(abs_demand+0.25f);
            snprintf(b,sizeof b,"FAULT_EVENT reason=%lu sample=%lu count=%ld requested=%u emitted=%lu remaining_mcounts=%ld\r\n",
                (unsigned long)event.reason,(unsigned long)event.sample,(long)event.count,
                requested,(unsigned long)event.emitted,(long)(event.remaining*1000.0f)); send(b);
            snprintf(b,sizeof b,"ANGLE_mrad prev=%ld now=%ld delta=%ld demand_mcounts=%ld\r\n",
                (long)(event.previous_angle*1000.0f),(long)(event.current_angle*1000.0f),
                (long)(event.delta*1000.0f),(long)(event.demand*1000.0f)); send(b);
            snprintf(b,sizeof b,"VECTOR_x1000 alpha=%ld beta=%ld magnitude_squared=%ld\r\n",
                (long)(event.alpha*1000.0f),(long)(event.beta*1000.0f),(long)(mag2*1000.0f)); send(b);
            snprintf(b,sizeof b,"FILTERED_HALL %u,%u,%u\r\n",
                (unsigned)event.filtered_hall[0],(unsigned)event.filtered_hall[1],(unsigned)event.filtered_hall[2]); send(b);
            send("HISTORY_START\r\nrelative_sample,relative_us,U,V,W\r\n");
            for(uint32_t i=0;i<history_used;i++) {
                const HallHistory *h=&history[(history_head+HISTORY_LEN-history_used+i)&(HISTORY_LEN-1U)];
                snprintf(b,sizeof b,"%ld,%ld,%u,%u,%u\r\n",
                    -(long)(uint32_t)(event.sample-h->sample),
                    -(long)((uint32_t)(event.cycle-h->cycle)/72U),
                    (unsigned)h->hall[0],(unsigned)h->hall[1],(unsigned)h->hall[2]); send(b);
            }
            snprintf(b,sizeof b,"0,0,%u,%u,%u\r\nHISTORY_END\r\n",
                (unsigned)event.hall[0],(unsigned)event.hall[1],(unsigned)event.hall[2]); send(b);
        }
    }

    if(wave_enabled && (now - wave_tick) >= 5U)
    {
        wave_tick = now;

        p = lock();

        uint16_t u = raw[0];
        uint16_t v = raw[1];
        uint16_t w = raw[2];
        /* -1 indicates no current filtered RUN sample. */
        int valid = (mode == RUN && initialized);
        int fu = valid ? (int)filtered[0] : -1;
        int fv = valid ? (int)filtered[1] : -1;
        int fw = valid ? (int)filtered[2] : -1;

        unlock(p);

        snprintf(b, sizeof b, "%lu,%u,%u,%u,%d,%d,%d\r\n",
                 (unsigned long)now,
                 (unsigned int)u,
                 (unsigned int)v,
                 (unsigned int)w, fu, fv, fw);

        send(b);
    }
}
