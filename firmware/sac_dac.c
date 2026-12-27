#include "sac_dac.h"

void DAC_Init(void)
{
    //选择P1.1引脚作为OA输出（DAC）
    P1SEL0|=BIT1;
    P1SEL1|=BIT1;
    //使能内部参考电压作为DAC的VREF
    PMMCTL0_H = PMMPW_H;                                // Unlock the PMM registers
    PMMCTL2 |= INTREFEN | REFVSEL_2;                    // Enable internal 2.5V reference
    while(!(PMMCTL2 & REFGENRDY));                      // 等待内部参考电压稳定
    //将SAC配置为DAC模式
    SAC0DAC=DACLSEL_2|DACSREF_1|DACIE;                  //定时器TB2.1触发DAC更新数据|内部参考电压|使能DAC|开启DAC中断
    SAC0DAC|=DACEN;
    SAC0OA=PSEL_1|PMUXEN_1|NSEL_1|NMUXEN|OAPM_0|OAEN|SACEN;    //正相输入端选择DAC|正相端使能|V-来源PGA|V-使能|电压跟随器|高功耗模式|使能运放|使能SAC
    SAC0PGA|=MSEL_1;
}

void TimerB_Init(void)
{
  //中断频率f_clk=48000
  TB2CCR0 = 511;                           // PWM Period/2
  TB2CCTL1 = OUTMOD_6;                       // TBCCR1 toggle/set
  TB2CCR1 = 100;                              // TBCCR1 PWM duty cycle
  TB2CTL = TBSSEL__SMCLK | MC_1 | TBCLR;     // SMCLK, up mode, clear TBR
}

void MPY32_Init(void)
{
    MPY32CTL0|=MPYDLYWRTEN_1|MPYOP1_32__16|MPYOP2_32__16|MPYM_1;
    RESLO = 0;
    RESHI = 0;
    SUMEXT = 0;
}

