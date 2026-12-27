#include"dds_engine.h"

u32 DDS_CalcFword(u32 f_out)
{
   u64 temp=f_out*MAX_PHASE_ACC;
   temp=temp/F_S;
   return temp;
}

void DDS_Update(u32 FWORD,u32 *phase_accumulator)
{
    *phase_accumulator+=FWORD;
}

u16 DDS_GetPhaseIndex(u32 *phase_accumulator,uint32_t pcw)
{
    return (u16)((*phase_accumulator+pcw)>> (32 - WAVE_TABLE_BITS));
}

uint32_t DDS_SetPhase(uint16_t angle)
{
    if(angle > 360) angle = 360;
    return (uint32_t)((uint64_t)angle * ANGLE_TO_PHASE_MUL);
}

uint16_t Phase_to_Angle(uint32_t phase)
{

    uint64_t temp = (uint64_t)phase * 360;  
    uint16_t angle = (uint16_t)(temp >> 32); 
    
    return angle; // 范围：0 ~ 359
}

