#include "external_control.h"

void External_Control_Init(void)
{
    P2DIR&=~(BIT0|BIT1|BIT2|BIT4|BIT5);
    P2REN|=(BIT0|BIT1|BIT2|BIT4|BIT5);
    P2IES&=~BIT0;   //A相上升沿触发中断
    P2IES|=(BIT1|BIT2|BIT4|BIT5); //按键下降沿触发中断
    P2IFG&=~(BIT0|BIT1|BIT2|BIT4|BIT5);
    P2IE|=(BIT0|BIT1|BIT2|BIT4|BIT5);
    P3DIR&=~BIT7;
    P3REN|=BIT7;
    P6DIR&=~BIT4;
    P6REN|=BIT4;
}
